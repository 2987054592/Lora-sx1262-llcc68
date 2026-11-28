//
// Created by 114514 on 2026/11/19.
//

#include "LoraManager.h"

#include "cmsis_os2.h"
#include "main.h"
#include "driver_sx1262.h"
#include "driver_llcc68.h"
#include <stdio.h>
#include <string.h>
//sx1262发送，llcc68接收

static ap_lora_runtime_t  s_llcc68_rt;
static lora_scan_result_t s_llcc68_result[672];   /* 对齐静态表最大长度 */

/* 由 FreeRtosHandler.c 创建的任务句柄 */
extern osThreadId_t Llcc68IrqTaskHandle;    /* IRQ 任务:读数据(STANDBY + 读 FIFO + 重挂) */
extern osThreadId_t Llcc68ChipTaskHandle;   /* LLCC68 芯片专属任务(= RX 业务任务) */
extern osThreadId_t Sx1262IrqTaskHandle;    /* SX1262 芯片专属 IRQ 任务(中断正式启用) */

/* ---------------------------- 固定参数(扫描表里没有的) -------------------- */
#define LORA_PAYLOAD          "VENDOR-HELLO"   /* 测试负载 */
#define LORA_PAYLOAD_LEN      12               /* 负载长度(显式包头会写入) */
#define LORA_SYNC_WORD        0x1424           /* LoRa 公共同步字(收发一致) */
#define LORA_TX_DBM           10               /* 发射功率 +10dBm(已验证值) */
#define LORA_RX_GAIN          0x94             /* 接收增益:默认 boost 档 */
#define LORA_PREAMBLE_SYMBOLS 8                /* 前导码 8 个符号(扫描表不含此项) */
#define LORA_CAD_DET_PEAK     24               /* CAD 检出峰值(与驱动示例一致) */
#define LORA_CAD_DET_MIN      10               /* CAD 最小检出值(与驱动示例一致) */

/* ---------------------------- 统计量 ---------------------------- */
volatile uint32_t g_tx_total = 0;   /* 已发总包数 */
volatile uint32_t g_rx_ok    = 0;   /* 收到且校验通过的包数 */
volatile uint32_t g_exti_cnt = 0;   /* DIO1 中断触发次数(诊断用) */

/* IRQ 任务取到的包,通过任务通知交给业务任务(通知本身即内存屏障) */

/* 两颗芯片的实例与 LibDriver 句柄 */
static LoraInstance    s_sx1262_inst;
static LoraInstance    s_llcc68_inst;
static sx1262_handle_t s_sx1262_handle;
static llcc68_handle_t s_llcc68_handle;

LoraInstance *lora_get_sx1262(void) {
    return &s_sx1262_inst;
}

LoraInstance *lora_get_llcc68(void) {
    return &s_llcc68_inst;
}

/* 从扫描表里挑一条作为默认工作参数(SF9 / BW125 / CR4-6,与调试验证过的组合一致)。
 * 找不到就退回表首项。收发两颗芯片必须用同一条,否则解调不了。 */
static const lora_scan_item_t *lora_pick_default_item(void) {
    for (uint16_t i = 0; i < g_lora_sx1262_scan_table_len; i++) {
        const lora_scan_item_t *it = &g_lora_sx1262_scan_table[i];
        if (it->sf == LORA_SF_9 && it->bw == LORA_BW_125K && it->cr == LORA_CR_4_6) {
            return it;
        }
    }
    return &g_lora_sx1262_scan_table[0];
}

/* LibDriver 的接收回调:在 irq_handler() 内部被调用(IRQ 任务上下文)。
 * 只有 RX_DONE 且带负载时才保存数据,其余事件(前导/同步字/CRC 错/超时)忽略。
 * 回调签名是驱动固定的(uint16_t, uint8_t*, uint16_t),无法带实例参数,
 * 所以拆成"通用实例回调 + 每颗芯片一个包装",包装里转发到对应实例。
 * 数据存在实例自己的 rx_active_buf,不再有全局接收缓冲。 */
static void lora_inst_rx_callback(LoraInstance *inst, uint16_t type, uint8_t *buf, uint16_t len) {
    inst->irq_status |= type;                      /* 关键:不丢弃非 RX_DONE,照单全收累计为位图 */
    if (type != LORA_IRQ_RX_DONE || buf == NULL || len == 0) {
        return;                                    /* 非 RX_DONE 不落数据,只记录事件位 */
    }
    if (len > (uint16_t)sizeof(inst->rx_active_buf)) {
        len = (uint16_t)sizeof(inst->rx_active_buf);
    }
    memcpy(inst->rx_active_buf, buf, len);
    inst->rx_len   = len;
    inst->rx_valid = (len >= LORA_PAYLOAD_LEN &&
                      memcmp(buf, LORA_PAYLOAD, LORA_PAYLOAD_LEN) == 0) ? 1 : 0;
}

/* 两个芯片专属的回调包装:驱动把我们没法带参数的回调转发到正确实例 */
static void lora_sx1262_rx_callback(uint16_t type, uint8_t *buf, uint16_t len) {
    lora_inst_rx_callback(&s_sx1262_inst, type, buf, len);
}
static void lora_llcc68_rx_callback(uint16_t type, uint8_t *buf, uint16_t len) {
    lora_inst_rx_callback(&s_llcc68_inst, type, buf, len);
}

/* DIO1 的硬件中断入口(HAL 弱符号,由 EXTI 中断服务程序调用)。
 * ISR 里只做最短的事:通知对应的 IRQ 任务去读数据,绝不做 SPI。
 * 任务链:ISR -> 各芯片 IrqTask(读数据) -> 各芯片 ChipTask(只做业务)。
 * 原来的 bug:SX_IQ_Pin 的 EXTI 被静默丢弃,现在两颗芯片完全对等。 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    BaseType_t woken = pdFALSE;

    if (GPIO_Pin == LC_IQ_Pin) {
        g_exti_cnt++;
        if (Llcc68IrqTaskHandle != NULL) {
            vTaskNotifyGiveFromISR((TaskHandle_t)Llcc68IrqTaskHandle, &woken);
        }
        portYIELD_FROM_ISR(woken);
    } else if (GPIO_Pin == SX_IQ_Pin) {
        g_exti_cnt++;
        if (Sx1262IrqTaskHandle != NULL) {
            vTaskNotifyGiveFromISR((TaskHandle_t)Sx1262IrqTaskHandle, &woken);
        }
        portYIELD_FROM_ISR(woken);
    }
}

/* 初始化两颗芯片并进入连续接收。
 * 由 LoraInitTask 在创建 LoraTestTask 之前调用一次;返回 0 = 成功。 */
uint8_t LoraInit(void) {
    const lora_scan_item_t *it = lora_pick_default_item();

    /* 回调必须在 bind 之前挂好(驱动会把 inst->callBack 拷进 handle,
     * 且 LibDriver 的 init 会检查回调非空;TX 侧不会真正收到包) */
    s_sx1262_inst.chip     = LORA_CHIP_SX1262;
    s_llcc68_inst.chip     = LORA_CHIP_LLCC68;
    s_sx1262_inst.callBack = lora_sx1262_rx_callback;
    s_llcc68_inst.callBack = lora_llcc68_rx_callback;

    /* 实例上的 task = "芯片专属业务任务"(不是中断标记任务):
     *   RX(LLCC68):Llcc68ChipTask 负责读包,后续扫描范围调度也在这里
     *   TX(SX1262):业务任务在 LoraTest 启动时自绑定 */
    s_llcc68_inst.task = (TaskHandle_t)Llcc68ChipTaskHandle;
    if (s_llcc68_inst.task == NULL) {
        return 6;   /* 芯片专属任务还没创建,无法挂接收 */
    }

    /* 1) 绑定句柄(LINK 宏 + 底层 init),内部会做长复位 */
    if (lora_driver_bind(&s_sx1262_inst, &s_sx1262_handle) != 0) {
        return 1;
    }
    if (lora_driver_bind(&s_llcc68_inst, &s_llcc68_handle) != 0) {
        return 2;
    }

    /* 2) 一次性模式配置:LoRa、DIO1 终止类事件、PA、缓冲基址等 */
    if (lora_radio_config(&s_sx1262_inst) != 0) {
        return 3;
    }
    if (lora_radio_config(&s_llcc68_inst) != 0) {
        return 4;
    }

    /* 3) 工作参数来自扫描表(频率/SF/BW/CR/CRC/IQ/负载长度),收发同一条 */
    lora_load_scan_item(&s_sx1262_inst, it);
    lora_load_scan_item(&s_llcc68_inst, it);
    /* 扫描表没有的项:前导码、显式包头、同步字、接收增益 */
    s_sx1262_inst.pkt.preamble_len = LORA_PREAMBLE_SYMBOLS;
    s_llcc68_inst.pkt.preamble_len = LORA_PREAMBLE_SYMBOLS;
    s_sx1262_inst.pkt.header       = LORA_HEADER_EXPLICIT;
    s_llcc68_inst.pkt.header       = LORA_HEADER_EXPLICIT;
    s_sx1262_inst.rf.sync_word = LORA_SYNC_WORD;
    s_llcc68_inst.rf.sync_word = LORA_SYNC_WORD;
    s_sx1262_inst.rf.tx_dbm    = LORA_TX_DBM;
    s_llcc68_inst.rf.tx_dbm    = LORA_TX_DBM;
    s_sx1262_inst.rf.rx_gain   = LORA_RX_GAIN;
    s_llcc68_inst.rf.rx_gain   = LORA_RX_GAIN;
    /* CAD 检出阈值(SX1262/LLCC68 都要显式给,扫描表里没有) */
    s_sx1262_inst.cad.det_peak = LORA_CAD_DET_PEAK;
    s_sx1262_inst.cad.det_min  = LORA_CAD_DET_MIN;
    s_llcc68_inst.cad.det_peak = LORA_CAD_DET_PEAK;
    s_llcc68_inst.cad.det_min  = LORA_CAD_DET_MIN;
    /* CAD 终止行为:检完即回 STANDBY,不自动切 RX(扫描场景) */
    s_sx1262_inst.cad.exit_mode = LORA_CAD_EXIT_ONLY;
    s_llcc68_inst.cad.exit_mode = LORA_CAD_EXIT_ONLY;
    s_sx1262_inst.cad.timeout   = 0;
    s_llcc68_inst.cad.timeout   = 0;

    //runtime内容初始化(仅 LLCC68 用于扫描;SX1262 作为 TX 信源不参与扫描)
    s_llcc68_inst.rt           = &s_llcc68_rt;
    s_llcc68_rt.inst           = &s_llcc68_inst;
    s_llcc68_rt.radio          = LORA_RADIO_IDLE;
    s_llcc68_rt.phase          = LORA_PHASE_IDLE;
    s_llcc68_rt.running        = 0;
    s_llcc68_rt.scan_table     = g_lora_llcc68_scan_table;
    s_llcc68_rt.scan_result    = s_llcc68_result;
    s_llcc68_rt.table_len      = g_lora_llcc68_scan_table_len;
    s_llcc68_rt.table_idx      = 0;
    s_llcc68_rt.lock_idx       = 0;
    s_llcc68_rt.round_cnt      = 0;
    s_llcc68_rt.round_limit    = 0;
    s_llcc68_rt.rx_timeout_ms  = 300;
    /* 本地测试:自动编排 SCAN -> MONITOR -> GUARD -> 回 SCAN 循环。
     * 后续接上位机后置 0,由指令逐个驱动模式。 */
    s_llcc68_rt.test_auto      = 1;
    s_llcc68_rt.test_stage     = 0;

    /* 4) LLCC68(RX)不再固定进连续接收:进入 CAD 盲扫模式。
     *    SX1262(TX)保持 STANDBY,由 LoraTest 按默认扫描项定频发包。 */

    /* 5) 初始化完成,开放 IRQ 任务处理。
     * 此前 SX1262/LLCC68 的 DIO1 处于复位/上电毛刺阶段,IRQ 任务对未初始化
     * 句柄执行 apply_config 会刷一堆 APPLY FAIL(return 2/3),这里后置开关。
     * 开门前顺便清空 IRQ 任务在初始化期间累计的毛刺通知计数,
     * 否则开门瞬间残留通知会立即被消费,多跑一次假的收包流程。 */
    ulTaskNotifyValueClear((TaskHandle_t)Sx1262IrqTaskHandle, 0xFFFFFFFF);
    ulTaskNotifyValueClear((TaskHandle_t)Llcc68IrqTaskHandle, 0xFFFFFFFF);
    s_sx1262_inst.ready = 1;
    s_llcc68_inst.ready = 1;

    /* 6) LLCC68 启动自动 CAD 盲扫。
     * 必须在 ready 置位之后发第一条 CAD,否则首个 CAD_DONE
     * 会被 IRQ 任务当成复位毛刺丢弃,扫描永远停在第一项。 */
    lora_rt_scan_start(&s_llcc68_inst);
    return 0;
}

/* 在 IRQ 任务中被调用:只负责"读数据",两芯片通用(参数化)。
 * 职责:STANDBY -> 读 FIFO -> 重挂接收 -> 通知本芯片业务任务。
 * 不做业务处理、不打印(业务归业务任务)。
 *
 * 关键点(踩过的坑):LibDriver 的 irq_handler() 在 RX_DONE 分支里
 * 直接读 FIFO,并不会先切 STANDBY。若在 RX continuous 下直接读,会出现:
 *   - 只读到前几个字节,后面是脏数据;
 *   - 同一次处理里的第二次 SPI 事务全是垃圾;
 *   - 数据起始位置随包累积偏移("OR-HELLO" / "ELLOVEN")。
 * 所以必须在这里手动 set_standby -> irq_handler -> continuous_receive。
 *
 * 通知规则:无条件通知本芯片业务任务,动作决策(重挂/推进/停在 STANDBY)
 * 全部由业务任务按 irq_status 决定(纯分层)。 */
void lora_rx_receive(LoraInstance *inst) {
    if (inst == NULL) {
        return;
    }
    /* 清上一次的结果,避免这次没有 RX_DONE 时误用旧值 */
    inst->rx_len     = 0;
    inst->rx_valid   = 0;
    inst->irq_status = 0;

    lora_set_idle(inst);          /* STANDBY_RC:静止状态下读 FIFO */
    lora_irq_handler(inst);       /* 驱动读状态并逐事件回调;RX_DONE 时数据已拷入 rx_active_buf */

    /* 纯分层:IRQ 任务只做"读",不做任何业务决策。
     * 无条件通知,由业务任务(lora_chip_process)看 irq_status 决定:
     * 重挂接收 / 推进状态机 / 停在 STANDBY。 */
    if (inst->task != NULL) {
        xTaskNotifyGive(inst->task);
    }
}

/* ============================ 方案A CAD 盲扫状态机 ============================
 * 职责收缩:runtime 只承载状态 + 结果表,硬件动作直接调 lora_* 系列
 * (不再绑函数指针做二次多态,避免驱动签名不匹配)。
 * 动作链:
 *   LoraInit -> lora_rt_scan_start() 发第一条 CAD
 *   CAD_DONE(DIO1) -> LoraIrqTask -> lora_rx_receive() 只转发事件
 *   -> lora_chip_process() 顶部按 phase==SCAN 分流到 lora_rt_scan_event()
 *   -> 记录本篇命中 + 发下一条 CAD(全表推进) */

/* 文件内辅助:把枚举打印成可读文本 */
static const char *lora_bw_str(lora_bw_t bw) {
    switch (bw) {
        case LORA_BW_125K: return "125k";
        case LORA_BW_250K: return "250k";
        case LORA_BW_500K: return "500k";
        default: return "?";
    }
}
static const char *lora_cr_str(lora_cr_t cr) {
    switch (cr) {
        case LORA_CR_4_5: return "4/5";
        case LORA_CR_4_6: return "4/6";
        case LORA_CR_4_7: return "4/7";
        case LORA_CR_4_8: return "4/8";
        default: return "?";
    }
}

/* ============================ SCAN/MONITOR/GUARD 状态机 ============================
 * 三者共用同一循环:CAD 探测 -> 命中切 RX 收一包(任意帧即可,不校验负载)
 *   -> 回 CAD 继续。区别只在"游标 + 轮数":
 *     SCAN    : table_idx 全表推进,1 轮结束
 *     MONITOR : 锁定 lock_idx 固定项,有限轮数(round_limit)
 *     GUARD   : 锁定 lock_idx 固定项,无限轮数(round_limit=0)
 * 子状态由 rt->radio 表达:CAD=正等 CAD 事件; RX=命中后正等收包/超时。
 * 软超时兜底:业务任务按 rx_timeout_ms 带超时等通知,超时空转一次,
 *   CAD 窗超时重发当前项,RX 窗超时推进一步,任何情况下都不会挂死。
 * 测试编排(test_auto=1):SCAN 完 -> MONITOR -> GUARD -> 回 SCAN 再循环,
 *   后续按上位机指令逐个驱动(此时 test_auto=0,模式结束即停)。 */

/* 本地测试编排参数(后续按上位机指令替换) */
#define TEST_LOCK_IDX          49    /* 锁定项:SF9/BW125/CR4-6 @433.125MHz(与默认发包一致) */
#define TEST_MONITOR_ROUNDS    10    /* MONITOR 测试轮数 */
#define TEST_GUARD_ROUNDS      30    /* GUARD 测试轮数(测试给有限值便于观察循环;正式 GUARD=0 无限) */

static const char *lora_phase_str(lora_phase_t p) {
    switch (p) {
        case LORA_PHASE_SCAN:   return "SCAN";
        case LORA_PHASE_MONITOR: return "MONITOR";
        case LORA_PHASE_GUARD:  return "GUARD";
        default:                return "IDLE";
    }
}

/* 发一条 CAD:SCAN 用 table_idx 指向的项,MONITOR/GUARD 用 lock_idx 项
 * (load_scan_item 换参数 + start_cad 全表配置) */
static void lora_rt_fire(LoraInstance *inst) {
    ap_lora_runtime_t *rt = inst->rt;
    if (rt == NULL || rt->scan_table == NULL || rt->table_len == 0) {
        return;
    }
    const lora_scan_item_t *it = (rt->phase == LORA_PHASE_SCAN)
                                 ? &rt->scan_table[rt->table_idx]
                                 : &rt->scan_table[rt->lock_idx];
    lora_load_scan_item(inst, it);
    rt->radio = LORA_RADIO_CAD;
    if (lora_start_cad(inst) != 0) {
        printf("[%s] CAD FAIL idx=%u\r\n", lora_phase_str(rt->phase),
               (unsigned)(rt->phase == LORA_PHASE_SCAN ? rt->table_idx : rt->lock_idx));
    }
}

/* 通用启动入口:重置该模式的游标/轮数,发第一条 CAD */
static void lora_rt_run(LoraInstance *inst, lora_phase_t phase,
                        uint16_t lock_idx, uint16_t round_limit) {
    ap_lora_runtime_t *rt = inst->rt;
    if (rt == NULL || rt->scan_table == NULL || rt->table_len == 0) {
        return;
    }
    rt->phase       = phase;
    rt->running     = 1;
    rt->lock_idx    = lock_idx;
    rt->round_cnt   = 0;
    rt->round_limit = round_limit;
    rt->table_idx   = 0;

    if (phase == LORA_PHASE_SCAN) {
        memset(rt->scan_result, 0, sizeof(lora_scan_result_t) * rt->table_len);
        printf("\r\n[SCAN] START total=%u\r\n", (unsigned)rt->table_len);
    } else {
        const lora_scan_item_t *it = &rt->scan_table[lock_idx];
        printf("\r\n[%s] START idx=%u SF%u BW%s CR%s @%luHz rounds=%u\r\n",
               lora_phase_str(phase), (unsigned)lock_idx,
               (unsigned)it->sf, lora_bw_str(it->bw), lora_cr_str(it->cr),
               (unsigned long)it->freq_hz, (unsigned)round_limit);
    }
    lora_rt_fire(inst);
}

/* 前置声明:lora_rt_step 推进时引用(定义在下方) */
static void lora_rt_next(LoraInstance *inst);

/* 通用步进:消费一次业务通知(CAD 事件 / RX 事件 / 软超时空转) */
static void lora_rt_step(LoraInstance *inst) {
    ap_lora_runtime_t *rt = inst->rt;
    if (rt == NULL || !rt->running) {
        return;
    }
    uint16_t cur_idx = (rt->phase == LORA_PHASE_SCAN) ? rt->table_idx : rt->lock_idx;
    lora_scan_result_t *res = &rt->scan_result[cur_idx];
    const char *pname = lora_phase_str(rt->phase);

    /* 软超时兜底:业务任务超时空转时 irq_status==0(没有新事件) */
    if (inst->irq_status == 0) {
        if (rt->radio == LORA_RADIO_RX) {
            /* 命中后 RX 确认窗一直没收到帧:算本轮探测结束,推进 */
            printf("[%s] idx=%u RX WAIT TIMEOUT\r\n", pname, (unsigned)cur_idx);
            lora_rt_next(inst);
        } else if (rt->radio == LORA_RADIO_CAD) {
            /* CAD 事件丢失:重发当前项,不推进(避免漏扫) */
            printf("[%s] idx=%u CAD TIMEOUT, retry\r\n", pname, (unsigned)cur_idx);
            lora_rt_fire(inst);
        }
        return;
    }

    if (rt->radio == LORA_RADIO_CAD) {
        /* --- CAD 事件回来了 --- */
        res->tried = 1;
        if (inst->irq_status & LORA_IRQ_CAD_DETECTED) {
            res->found = 1;
            res->rssi = lora_get_rssi(inst);
            res->last_seen_ms = HAL_GetTick();
            printf("[%s] idx=%u HIT SF%u BW%s CR%s @%luHz rssi=%d\r\n",
                   pname, (unsigned)cur_idx,
                   (unsigned)rt->scan_table[cur_idx].sf,
                   lora_bw_str(rt->scan_table[cur_idx].bw),
                   lora_cr_str(rt->scan_table[cur_idx].cr),
                   (unsigned long)rt->scan_table[cur_idx].freq_hz, (int)res->rssi);
            /* 命中 -> 切 RX 收一包做确认(任意帧即可) */
            if (lora_start_rx(inst) == 0) {
                rt->radio = LORA_RADIO_RX;
            } else {
                lora_rt_next(inst);   /* 物理失败直接走下一步 */
            }
        } else {
            lora_rt_next(inst);       /* 未命中直接推进 */
        }
    } else if (rt->radio == LORA_RADIO_RX) {
        /* --- RX 确认窗收尾(RX_DONE 或 CRC_ERR/TIMEOUT) --- */
        if (inst->irq_status & LORA_IRQ_RX_DONE) {
            res->frame_cnt++;
            printf("[%s] idx=%u RX frame len=%u data=%.*s\r\n",
                   pname, (unsigned)cur_idx, (unsigned)inst->rx_len,
                   (inst->rx_len < 16 ? inst->rx_len : 16), (const char *)inst->rx_active_buf);
        } else {
            printf("[%s] idx=%u RX done(no frame)\r\n", pname, (unsigned)cur_idx);
        }
        lora_rt_next(inst);
    }

    /* 消费即清零:防止下次软超时空转时残留事件被重复消费 */
    inst->irq_status = 0;
}

/* 测试编排:当前模式结束后自动切换到下一模式(SCAN->MONITOR->GUARD->回SCAN)。
 * test_auto=0 时只停不停带(供上位机逐个驱动的场景)。 */
static void lora_rt_test_transition(LoraInstance *inst) {
    ap_lora_runtime_t *rt = inst->rt;
    if (rt == NULL) {
        return;
    }
    if (!rt->test_auto) {
        rt->running = 0;
        rt->radio   = LORA_RADIO_IDLE;
        rt->phase   = LORA_PHASE_IDLE;
        return;
    }
    switch (rt->phase) {
        case LORA_PHASE_SCAN:
            rt->test_stage = 1;
            lora_rt_run(inst, LORA_PHASE_MONITOR, TEST_LOCK_IDX, TEST_MONITOR_ROUNDS);
            break;
        case LORA_PHASE_MONITOR:
            rt->test_stage = 2;
            lora_rt_run(inst, LORA_PHASE_GUARD, TEST_LOCK_IDX, TEST_GUARD_ROUNDS);
            break;
        case LORA_PHASE_GUARD:
            rt->test_stage = 0;
            lora_rt_run(inst, LORA_PHASE_SCAN, 0, 0);   /* 回 SCAN,再来一圈 */
            break;
        default:
            rt->running = 0;
            rt->radio   = LORA_RADIO_IDLE;
            rt->phase   = LORA_PHASE_IDLE;
            break;
    }
}

/* 统一推进策略:三种模式在此分歧。
 * SCAN:游标推进,扫完 1 轮走测试编排;MONITOR:计数,到上限走编排;
 * GUARD:计数,round_limit=0 时无限,测试给有限值验收循环。 */
static void lora_rt_next(LoraInstance *inst) {
    ap_lora_runtime_t *rt = inst->rt;
    if (rt == NULL || !rt->running) {
        return;
    }
    switch (rt->phase) {
        case LORA_PHASE_SCAN: {
            rt->table_idx++;
            if (rt->table_idx < rt->table_len) {
                lora_rt_fire(inst);
            } else {
                uint16_t hits = 0;
                for (uint16_t i = 0; i < rt->table_len; i++) {
                    if (rt->scan_result[i].found) {
                        hits++;
                    }
                }
                printf("SCAN DONE hits=%u/%u\r\n", (unsigned)hits, (unsigned)rt->table_len);
                lora_rt_test_transition(inst);
            }
            break;
        }
        case LORA_PHASE_MONITOR: {
            rt->round_cnt++;
            if (rt->round_limit > 0 && rt->round_cnt >= rt->round_limit) {
                printf("MONITOR DONE rounds=%u idx=%u\r\n",
                       (unsigned)rt->round_cnt, (unsigned)rt->lock_idx);
                lora_rt_test_transition(inst);
            } else {
                lora_rt_fire(inst);   /* 还是锁定项 */
            }
            break;
        }
        case LORA_PHASE_GUARD: {
            rt->round_cnt++;
            if (rt->round_limit > 0 && rt->round_cnt >= rt->round_limit) {
                printf("GUARD DONE rounds=%u idx=%u\r\n",
                       (unsigned)rt->round_cnt, (unsigned)rt->lock_idx);
                lora_rt_test_transition(inst);
            } else {
                lora_rt_fire(inst);   /* 还是锁定项,永不停止 */
            }
            break;
        }
        default:
            break;
    }
}

/* 启动一轮全表扫描(1 轮,结束由测试编排决定是否切 MONITOR) */
void lora_rt_scan_start(LoraInstance *inst) {
    ap_lora_runtime_t *rt = inst->rt;
    if (rt != NULL) {
        rt->test_stage = 0;
    }
    lora_rt_run(inst, LORA_PHASE_SCAN, 0, 0);
}

/* 重点监测:锁定某项固定轮数,到达后停止(不含自动编排时) */
void lora_rt_monitor_start(LoraInstance *inst, uint16_t lock_idx, uint16_t rounds) {
    lora_rt_run(inst, LORA_PHASE_MONITOR, lock_idx, rounds);
}

/* 控守:锁定某项长期值守(round_limit=0 = 无限轮) */
void lora_rt_guard_start(LoraInstance *inst, uint16_t lock_idx) {
    lora_rt_run(inst, LORA_PHASE_GUARD, lock_idx, 0);
}

/* 在芯片业务任务中被调用:只做业务、只做决策,两芯片通用(参数化)。
 * 纯分层:IRQ 任务只负责"读并通知",这里按 irq_status 决定下一步动作。
 * 分发规则:任一模式 running 时全部交给状态机 lora_rt_step(状态机内部
 * 自行发起 CAD/RX 命令);停表(IDLE)长听时按事件位决定重挂接收 or 停 STANDBY。
 * 不再有跨芯片握手:LoraTest 已改为纯发包信源,不做丢包统计。 */
void lora_chip_process(LoraInstance *inst) {
    if (inst == NULL) {
        return;
    }
    /* 运行阶段分流:SCAN/MONITOR/GUARD 任一 running 时,所有来自 IRQ 的
     * 通知都交给通用状态机 lora_rt_step(不落收包逻辑,收包数据统一
     * 在状态机的 RX 确认窗里消费)。状态机内部自行发下一条 CAD/RX。 */
    if (inst->rt != NULL && inst->rt->running) {
        lora_rt_step(inst);
        return;
    }

    /* 停表(IDLE)长听:按事件位决定动作。
     * 芯片被 IRQ 任务读完已停在 STANDBY,继续听必须重发 SET_RX。 */
    if (inst->irq_status & (LORA_IRQ_RX_DONE | LORA_IRQ_CRC_ERR | LORA_IRQ_TIMEOUT)) {
        if (inst->rx_valid) {
            g_rx_ok++;
            printf("RX OK len=%u data=%.*s\r\n", (unsigned)inst->rx_len,
                   LORA_PAYLOAD_LEN, (const char *)inst->rx_active_buf);
        } else {
            printf("RX bad len=%u\r\n", (unsigned)inst->rx_len);
        }
        lora_start_rx(inst);      /* 重挂:重新进入连续接收继续听 */
    }
    /* TX_DONE / CAD 事件等其余情况:停在 STANDBY 不动。
     * TX 芯片发完等下一次 lora_send;停表态不会主动发 CAD,残留事件忽略。 */
}

/* TX 业务任务:纯发包信源(本地测试)。
 * 用默认工作参数(SF9/BW125/CR4-6)定频持续发包,不做握手/丢包统计;
 * 对面 LLCC68 由 LoraInit 启动自动 CAD 盲扫,靠 CAD_DETECTED 撞上本条。 */
void LoraTest(void) {
    uint8_t msg[] = LORA_PAYLOAD;
    const uint8_t msg_len = sizeof(msg) - 1;
    const lora_scan_item_t *it;

    /* 业务任务把自己登记为 SX1262 的专属任务(IRQ 任务转发通知用) */
    s_sx1262_inst.task = xTaskGetCurrentTaskHandle();

    /* 定频信源:用默认扫描项,收发一致才能被 LLCC68 的 CAD 检出 */
    it = lora_pick_default_item();
    if (it != NULL) {
        lora_load_scan_item(&s_sx1262_inst, it);
        s_sx1262_inst.pkt.preamble_len = LORA_PREAMBLE_SYMBOLS;
        s_sx1262_inst.pkt.header       = LORA_HEADER_EXPLICIT;
        s_sx1262_inst.rf.sync_word     = LORA_SYNC_WORD;
    }

    printf("\r\nLoRa TX beacon(SF9/BW125k/CR4-6) start\r\n");

    for (;;) {
        /* 发送前把包头长度设成实际负载长度(lora_send 内部写显式包头) */
        s_sx1262_inst.pkt.payload_len = msg_len;
        if (lora_send(&s_sx1262_inst, msg, msg_len) != 0) {
            printf("TX FAIL (tx=%u)\r\n", (unsigned)g_tx_total);
        }
        g_tx_total++;
        if ((g_tx_total % 20) == 0) {
            printf("TX total=%u\r\n", (unsigned)g_tx_total);
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}