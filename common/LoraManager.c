//
// Created by 114514 on 2026/11/19.
//

#include "LoraManager.h"

#include "cmsis_os2.h"
#include "main.h"
#include "driver_sx1262.h"
#include "driver_llcc68.h"
#include "../App/Tcp/TcpDataProcess.h"
#include <stdio.h>
#include <string.h>


static ap_lora_runtime_t  s_sx1262_rt;
static ap_lora_runtime_t  s_llcc68_rt;
/* 两颗芯片各一扫描结果表(上限对齐动态配置最大条目)。
 * 两芯片都可做 RX/SCAN/MONITOR/GUARD,故各分配一张。
 * 放主 RAM .bss(启动自动清零);运行期读取点均在 lora_rt_run 的 SCAN 分支
 * memset 之后,先写后读,无初始化依赖 */
static lora_scan_result_t s_sx1262_scan_result[LORA_DYN_MAX_ITEMS];
static lora_scan_result_t s_llcc68_scan_result[LORA_DYN_MAX_ITEMS];

/* 由 FreeRtosHandler.c 创建的任务句柄(每颗芯片各一套:IRQ 读数据 + 芯片业务)
 *   IrqTask  : 只读数据(STANDBY + 读 FIFO + 重挂),SPI 只在这里做
 *   ChipTask : 芯片专属业务任务(RX/扫描/MONITOR/GUARD + TX 发送) */
extern osThreadId_t Llcc68IrqTaskHandle;    /* LLCC68 IRQ 任务:读数据 */
extern osThreadId_t Llcc68ChipTaskHandle;   /* LLCC68 芯片业务任务:RX/扫描 + TX */
extern osThreadId_t Sx1262IrqTaskHandle;    /* SX1262 IRQ 任务:读数据 */
extern osThreadId_t Sx1262ChipTaskHandle;   /* SX1262 芯片业务任务:RX/扫描 + TX */

/* ---------------------------- 固定参数(扫描表里没有的) -------------------- */
#define LORA_PAYLOAD          "VENDOR-HELLO"   /* 测试负载 */
#define LORA_PAYLOAD_LEN      12               /* 负载长度(显式包头会写入) */
#define LORA_SYNC_WORD        0x1424           /* LoRa 公共同步字(收发一致) */
/* LC(LLCC68) 模块发射功率上限:实测 >=-3dBm 的 PA 偏置电流会使芯片模拟前端
 * 永久楔死(CAD/DIO1 全灭,硬复位都难恢复),-6dBm 起安全且可上天(见排障记录)。
 * 上位机下发的更高功率在固件侧钳制到此值并打印告警。 */
#define LORA_LC_TX_DBM_MAX    (-6)
/* SX1262 发射功率上限:2026-11-30 起同样的"高功率 PA 电流引发楔死/整机挂死"
 * 现象出现在 SX 上(实测 -9~-3dBm 安全,+10dBm 两包即 BUSY 卡死,0dBm 间歇性
 * IWDG 复位;而前一天 +10dBm 尚可发 75 包,硬件在持续恶化)。固件侧同样钳制,
 * 硬件检修(供电/天线/接地)后再放开。 */
#define LORA_SX_TX_DBM_MAX    (-6)
#define LORA_TX_DBM           10               /* 发射功率 +10dBm(已验证值) */
#define LORA_RX_GAIN          0x94             /* 接收增益:默认 boost 档 */
#define LORA_PREAMBLE_SYMBOLS 8                /* 前导码 8 个符号(扫描表不含此项) */
#define LORA_CAD_DET_PEAK     24               /* CAD 检出峰值(与驱动示例一致) */
#define LORA_CAD_DET_MIN      10               /* CAD 最小检出值(与驱动示例一致) */

/* ---------------------------- 统计量 ---------------------------- */
volatile uint32_t g_rx_ok    = 0;   /* 收到且校验通过的包数 */
volatile uint32_t g_exti_cnt = 0;   /* DIO1 中断触发次数(诊断用) */
volatile uint32_t g_diag_irq_read_cnt[2] = {0, 0};   /* [0]=SX1262 [1]=LLCC68 IRQ 任务完成一次读链(排障) */
volatile uint32_t g_diag_exti_cnt[2] = {0, 0};       /* 分芯片 EXTI 计数:[0]=SX [1]=LC(排障) */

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

/* 芯片号 -> 实例:上层从命令载荷 cmd.chip 解析目标,未知号返回 NULL */
LoraInstance *lora_get_by_chip(uint8_t chip) {
    switch (chip) {
        case LORA_CHIP_SX1262: return &s_sx1262_inst;
        case LORA_CHIP_LLCC68: return &s_llcc68_inst;
        default:               return NULL;
    }
}

/* 默认工作参数(SF9 / BW125 / CR4-6 @433.125MHz,与调试验证过的组合一致)。
 * 收发两颗芯片必须用同一条,否则解调不了。动态扫描配置下发前以此为初值。 */
static const lora_scan_item_t s_default_item = {
    433125000U, LORA_SF_9, LORA_BW_125K, LORA_CR_4_6,
    LORA_LDRO_DISABLE, LORA_CRC_ENABLE, LORA_HEADER_EXPLICIT, LORA_IQ_NORMAL,
    8, LORA_CAD_SYMBOL_8
};

/* 芯片 + 带宽 -> 允许的最大 SF(返回 0 表示该带宽不支持)。
 *   SX1262/SX1268 : SF5..SF12(各带宽)
 *   LLCC68        : BW125 -> SF5..SF9
 *                   BW250 -> SF5..SF10
 *                   BW500 -> SF5..SF11
 * 所有"下发/扫描裁剪/参数校验"统一走这里,避免三处各写一遍。 */
static uint8_t lora_sf_max_for(lora_chip_t chip, lora_bw_t bw) {
    if (chip == LORA_CHIP_LLCC68) {
        switch (bw) {
            case LORA_BW_125K: return LORA_SF_9;
            case LORA_BW_250K: return LORA_SF_10;
            case LORA_BW_500K: return LORA_SF_11;
            default:           return 0;      /* 不支持的带宽 */
        }
    }
    return LORA_SF_12;                        /* SX1262/SX1268 */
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
/* ===== 中断风暴检测(排障"PA 发射导致 IWDG 整机复位") =====
 * RF 耦合进 DIO1 会在 1ms 内产生海量边沿,ISR 持续抢占饿死所有任务(含喂狗),
 * 5 秒后 IWDG 复位。此处在 ISR 里统计同一 tick 内的连续边沿,超过阈值判定为
 * 风暴,立即关闭 EXTI 线保命,置标志由看门狗 DIAG 打印取证。 */
volatile uint32_t g_diag_storm_flags = 0;   /* bit0=SX 风暴 bit1=LC 风暴 */
volatile uint32_t g_diag_storm_edges = 0;   /* 风暴判定时 1ms 内的边沿数 */

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    BaseType_t woken = pdFALSE;
    static uint32_t last_tick[2] = {0, 0};
    static uint32_t burst[2] = {0, 0};
    uint32_t now = HAL_GetTick();
    uint8_t idx = (GPIO_Pin == SX_IQ_Pin) ? 0 : 1;

    if (GPIO_Pin == LC_IQ_Pin || GPIO_Pin == SX_IQ_Pin) {
        /* 风暴检测:同一 ms 内边沿 >=50 即判风暴 */
        if (now == last_tick[idx]) {
            burst[idx]++;
            if (burst[idx] >= 50) {
                g_diag_storm_edges = burst[idx];
                if (idx == 0) {
                    g_diag_storm_flags |= 1UL;
                    HAL_NVIC_DisableIRQ(EXTI9_5_IRQn);   /* SX(PC8) */
                } else {
                    g_diag_storm_flags |= 2UL;
                    HAL_NVIC_DisableIRQ(EXTI15_10_IRQn); /* LC(PC12) */
                }
                last_tick[idx] = 0;
                burst[idx] = 0;
                return;   /* 已关线,不再通知 */
            }
        } else {
            last_tick[idx] = now;
            burst[idx] = 1;
        }
        g_exti_cnt++;
        g_diag_exti_cnt[idx]++;
    }

    if (GPIO_Pin == LC_IQ_Pin) {
        if (Llcc68IrqTaskHandle != NULL) {
            vTaskNotifyGiveFromISR((TaskHandle_t)Llcc68IrqTaskHandle, &woken);
        }
        portYIELD_FROM_ISR(woken);
    } else if (GPIO_Pin == SX_IQ_Pin) {
        if (Sx1262IrqTaskHandle != NULL) {
            vTaskNotifyGiveFromISR((TaskHandle_t)Sx1262IrqTaskHandle, &woken);
        }
        portYIELD_FROM_ISR(woken);
    }
}

/* 初始化两颗芯片(绑定驱动 + 模式配置 + 默认参数 + runtime 清零)。
 * 由 LoraInitTask 调用一次;返回 0 = 成功。 */
uint8_t LoraInit(void) {
    const lora_scan_item_t *it = &s_default_item;

    /* 回调必须在 bind 之前挂好(驱动会把 inst->callBack 拷进 handle,
     * 且 LibDriver 的 init 会检查回调非空;TX 侧不会真正收到包) */
    s_sx1262_inst.chip     = LORA_CHIP_SX1262;
    s_llcc68_inst.chip     = LORA_CHIP_LLCC68;
    s_sx1262_inst.callBack = lora_sx1262_rx_callback;
    s_llcc68_inst.callBack = lora_llcc68_rx_callback;

    /* 实例上的 task = "本芯片的专属业务任务"(每颗芯片一颗 LoraChipTask):
     *   RX/扫描/MONITOR/GUARD 由 DIO1 事件驱动;TX 时由它自己跑 lora_tx_step。 */
    s_llcc68_inst.task = (TaskHandle_t)Llcc68ChipTaskHandle;
    if (s_llcc68_inst.task == NULL) {
        return 6;   /* LLCC68 业务任务还没创建,无法挂接收 */
    }
    s_sx1262_inst.task = (TaskHandle_t)Sx1262ChipTaskHandle;
    if (s_sx1262_inst.task == NULL) {
        return 7;   /* SX1262 业务任务还没创建,无法挂接收 */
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

    //runtime内容初始化(两颗芯片对称:SX1262 可扫描/发,TX 只是其中一种 phase)
    s_sx1262_inst.rt           = &s_sx1262_rt;
    s_sx1262_rt.inst           = &s_sx1262_inst;
    s_sx1262_rt.radio          = LORA_RADIO_IDLE;
    s_sx1262_rt.phase          = LORA_PHASE_IDLE;
    s_sx1262_rt.running        = 0;
    s_sx1262_rt.scan_table     = NULL;
    s_sx1262_rt.scan_result    = s_sx1262_scan_result;
    s_sx1262_rt.table_len      = 0;
    s_sx1262_rt.table_idx      = 0;
    s_sx1262_rt.tgt_item       = (lora_scan_item_t){0};
    s_sx1262_rt.tgt_res        = (lora_scan_result_t){0};
    s_sx1262_rt.round_cnt      = 0;
    s_sx1262_rt.round_limit    = 0;
    s_sx1262_rt.rx_timeout_ms  = 300;
    s_sx1262_rt.test_auto      = 0;
    s_sx1262_rt.test_stage     = 0;
    memset(s_sx1262_rt.tx_payload, 0, LORA_TX_PAYLOAD_MAX);
    s_sx1262_rt.tx_payload_len  = 0;
    s_sx1262_rt.tx_interval_ms  = 0;
    s_sx1262_rt.tx_total        = 0;

    s_llcc68_inst.rt           = &s_llcc68_rt;
    s_llcc68_rt.inst           = &s_llcc68_inst;
    s_llcc68_rt.radio          = LORA_RADIO_IDLE;
    s_llcc68_rt.phase          = LORA_PHASE_IDLE;
    s_llcc68_rt.running        = 0;
    s_llcc68_rt.scan_table     = NULL;               /* 动态配置:不再用静态表 */
    s_llcc68_rt.scan_result    = s_llcc68_scan_result;
    s_llcc68_rt.table_len      = 0;                  /* 由模拟/上位机下发配置后同步 */
    s_llcc68_rt.table_idx      = 0;
    s_llcc68_rt.tgt_item       = (lora_scan_item_t){0};   /* MONITOR/GUARD 单点项:任务启动时由上位机完整参数填充 */
    s_llcc68_rt.tgt_res        = (lora_scan_result_t){0}; /* 单点结果槽清零 */
    s_llcc68_rt.round_cnt      = 0;
    s_llcc68_rt.round_limit    = 0;
    s_llcc68_rt.rx_timeout_ms  = 300;
    /* 接上位机 TCP 后:test_auto=0,模式由指令逐个驱动,结束即停。
     * 保留下方 lora_sim_host_scan_start() 兜底:无 TCP 时先跑一轮默认 SCAN。 */
    s_llcc68_rt.test_auto      = 0;
    s_llcc68_rt.test_stage     = 0;
    memset(s_llcc68_rt.tx_payload, 0, LORA_TX_PAYLOAD_MAX);
    s_llcc68_rt.tx_payload_len  = 0;
    s_llcc68_rt.tx_interval_ms  = 0;
    s_llcc68_rt.tx_total        = 0;

    /* 4) 开机两芯片均不进连续接收,全部模式(扫描/监测/控守/TX)由上位机 TCP 指令
     *    动态驱动;TX_REQ 下发参数后由该芯片自己的 LoraChipTask(lora_tx_step)
     *    按 TX_DONE 节拍持续发送。 */

    /* 5) 初始化完成,开放 IRQ 任务处理。
     * 此前 SX1262/LLCC68 的 DIO1 处于复位/上电毛刺阶段,IRQ 任务对未初始化
     * 句柄执行 apply_config 会刷一堆 APPLY FAIL(return 2/3),这里后置开关。
     * 开门前顺便清空 IRQ 任务在初始化期间累计的毛刺通知计数,
     * 否则开门瞬间残留通知会立即被消费,多跑一次假的收包流程。 */
    ulTaskNotifyValueClear((TaskHandle_t)Sx1262IrqTaskHandle, 0xFFFFFFFF);
    ulTaskNotifyValueClear((TaskHandle_t)Llcc68IrqTaskHandle, 0xFFFFFFFF);
    s_sx1262_inst.ready = 1;
    s_llcc68_inst.ready = 1;

    /* 6) 开机默认不自动扫描:扫描/重点监测/控守全部由上机位 TCP 指令驱动。
     * 注意:必须是 ready 置位后由命令入口发第一条 CAD,否则首个 CAD_DONE
     * 会被 IRQ 任务当成复位毛刺丢弃,扫描永远停在第一项。
     * (sim 兜底函数 lora_sim_host_scan_start() 保留,调试时可手动恢复调用) */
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
    g_diag_irq_read_cnt[inst->chip == LORA_CHIP_SX1262 ? 0 : 1]++;   /* 排障:完成一次读链 */
}

/* ============================ 方案A CAD 盲扫状态机 ============================
 * 职责收缩:runtime 只承载状态 + 结果表,硬件动作直接调 lora_* 系列
 * (不再绑函数指针做二次多态,避免驱动签名不匹配)。
 * 动作链:
 *   LoraInit -> lora_sim_host_scan_start()(模拟上位机下发参数) -> lora_rt_scan_start() 发第一条 CAD
 *   CAD_DONE(DIO1) -> LoraIrqTask -> lora_rx_receive() 只转发事件
 *   -> lora_chip_process() 顶部按 phase==SCAN 分流到 lora_rt_step()
 *   -> 记录本篇命中 + 按动态表反推(lora_dyn_at)发下一条 CAD(全表推进) */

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
 * 区别只在"游标 + 轮数":
 *     SCAN    : table_idx 全表推进,1 轮结束
 *     MONITOR : 固定单点 tgt_item,有限轮数(round_limit)
 *     GUARD   : 固定单点 tgt_item,无限轮数(round_limit=0)
 * 单点模式完全独立:不经动态表,上位机直接下发完整参数集。
 * 子状态由 rt->radio 表达:CAD=正等 CAD 事件; RX=命中后正等收包/超时。
 * 软超时兜底:业务任务按 rx_timeout_ms 带超时等通知,超时空转一次,
 *   CAD 窗超时重发当前项,RX 窗超时推进一步,任何情况下都不会挂死。
 * 测试编排(test_auto=1):SCAN 完 -> MONITOR -> GUARD -> 回 SCAN 再循环,
 *   后续按上位机指令逐个驱动(此时 test_auto=0,模式结束即停)。 */

/* 本地测试编排参数(后续按上位机指令替换) */
#define TEST_MONITOR_ROUNDS    10    /* MONITOR 测试轮数 */
#define TEST_GUARD_ROUNDS      30    /* GUARD 测试轮数(测试给有限值便于观察循环;正式 GUARD=0 无限) */

/* 测试编排用固定单点项(与默认发包参数一致:SF9/BW125/CR4-6 @433.125MHz)。
 * 不再依赖动态表锁定,与上位机 MONITOR/GUARD 走完全一致的 tgt_item 路径。 */
static const lora_scan_item_t s_test_tgt = {
    .freq_hz = 433125000U,
    .sf      = LORA_SF_9,
    .bw      = LORA_BW_125K,
    .cr      = LORA_CR_4_6,
    .ldro    = LORA_LDRO_DISABLE,
    .crc     = LORA_CRC_ENABLE,
    .header  = LORA_HEADER_EXPLICIT,
    .iq      = LORA_IQ_NORMAL,
    .payload_len = 8,
    .cad_sym     = LORA_CAD_SYMBOL_8,
};

/* 上位机快照回填(定义在文件尾;状态机模式结束处提前引用) */
void lora_host_fill_stat(LoraInstance *inst, uint8_t kind, lora_ap_stat_t *st);

static const char *lora_phase_str(lora_phase_t p) {
    switch (p) {
        case LORA_PHASE_SCAN:    return "SCAN";
        case LORA_PHASE_MONITOR: return "MONITOR";
        case LORA_PHASE_GUARD:   return "GUARD";
        case LORA_PHASE_TX:      return "TX";
        default:                 return "IDLE";
    }
}

/* 动态索引反推(仅 SCAN 用):idx -> 参数组合。
 * 遍历顺序:BW 分组(外层) -> 组内 SF(中层) -> 频率(最内层)。
 * 组块大小 = n_sf × n_freq;组内 rem 除/模 一次拆出 SF 序号与频点序号。 */
static lora_scan_item_t lora_dyn_at(const ap_lora_runtime_t *rt, uint16_t idx) {
    const lora_scan_config_t *cfg = &rt->dyn_cfg;
    lora_scan_item_t it;
    uint32_t rem   = idx;
    uint8_t  g     = 0;
    uint32_t n_freq = cfg->n_freq;                     /* 单 SF 的频点块大小(组内频点数) */

    /* 第①步:定位带宽分组 */
    while (g < cfg->n_group && rem >= (uint32_t)cfg->group[g].n_sf * n_freq) {
        rem -= (uint32_t)cfg->group[g].n_sf * n_freq;
        g++;
    }

    /* 第②步:组内拆 SF 序号与频点序号 */
    uint32_t sf_off = rem / n_freq;
    uint32_t f_off  = rem % n_freq;

    /* 第③步:组装参数(频率/BW/SF 枚举,其余取默认) */
    it.freq_hz = cfg->freq_start + f_off * cfg->freq_step;
    it.bw      = cfg->group[g].bw;
    it.sf      = cfg->group[g].sf[sf_off];
    it.cr      = LORA_CR_4_6;
    it.ldro    = (it.sf >= LORA_SF_11 && it.bw == LORA_BW_125K)
                 ? LORA_LDRO_ENABLE : LORA_LDRO_DISABLE;
    it.crc     = LORA_CRC_ENABLE;
    it.header  = LORA_HEADER_EXPLICIT;
    it.iq      = LORA_IQ_NORMAL;
    it.payload_len = 8;
    it.cad_sym     = (lora_cad_sym_t)rt->inst->cad.symbol_num;  /* CAD 符号数为芯片级配置(CAD_CFG_REQ 下发) */
    return it;
}

/* 发一条 CAD:SCAN 用 table_idx 指向的动态项,MONITOR/GUARD 用固定单点项 tgt_item
 * (load_scan_item 换参数 + start_cad 全表配置)。 */
static void lora_rt_fire(LoraInstance *inst) {
    ap_lora_runtime_t *rt = inst->rt;
    if (rt == NULL) {
        return;
    }
    lora_scan_item_t it;
    if (rt->phase == LORA_PHASE_SCAN) {
        if (rt->table_len == 0 || rt->dyn_cfg.total == 0) {
            return;                                     /* SCAN 需要有效动态表 */
        }
        it = lora_dyn_at(rt, rt->table_idx);
    } else {
        it = rt->tgt_item;                              /* MONITOR/GUARD:固定单点,不经动态表 */
    }
    lora_load_scan_item(inst, &it);
    rt->radio = LORA_RADIO_CAD;
    if (lora_start_cad(inst) != 0) {
        printf("[%s] CAD FAIL freq=%lu\r\n", lora_phase_str(rt->phase), (unsigned long)it.freq_hz);
    }
}

/* 上位机完整参数 -> MONITOR/GUARD 固定单点项(不经动态表反推)。
 * sync_word 单独落到 inst->rf.sync_word(扫描项结构不含同步字)。 */
static lora_scan_item_t lora_build_fixed_item(const lora_ap_mg_req_t *req) {
    lora_scan_item_t it;
    it.freq_hz     = req->freq_hz;
    it.sf          = (lora_sf_t)req->sf;
    it.bw          = (lora_bw_t)req->bw;
    it.cr          = (lora_cr_t)req->cr;
    it.ldro        = (lora_ldro_t)req->ldro;
    it.crc         = (lora_crc_t)(req->crc ? LORA_CRC_ENABLE : LORA_CRC_DISABLE);
    it.header      = (lora_header_t)(req->header ? LORA_HEADER_IMPLICIT : LORA_HEADER_EXPLICIT);
    it.iq          = (lora_iq_t)(req->iq ? LORA_IQ_INVERTED : LORA_IQ_NORMAL);
    it.payload_len = req->pkt_len;
    it.cad_sym     = LORA_CAD_SYMBOL_8;   /* CAD 符号数由芯片级 CAD_CFG_REQ 全局决定,此处固定占位 */
    return it;
}

/* 通用启动入口:重置该模式的游标/轮数,发第一条 CAD。
 * SCAN:tgt==NULL 用动态表;MONITOR/GUARD:tgt 固定单点项。 */
static void lora_rt_run(LoraInstance *inst, lora_phase_t phase,
                        const lora_scan_item_t *tgt, uint16_t round_limit) {
    ap_lora_runtime_t *rt = inst->rt;
    if (rt == NULL) {
        return;
    }
    if (phase == LORA_PHASE_SCAN) {
        if (rt->table_len == 0 || rt->dyn_cfg.total == 0) {
            return;
        }
    } else if (tgt == NULL) {
        return;
    }
    rt->phase       = phase;
    rt->running     = 1;
    rt->table_idx   = 0;
    rt->round_cnt   = 0;
    rt->round_limit = round_limit;
    rt->round_hits  = 0;                 /* 每个新任务清零 RX 成功计数(快照 hits 数据源) */
    if (tgt != NULL) {
        rt->tgt_item = *tgt;             /* 固定单点项快照(MONITOR/GUARD 唯一数据源) */
    }

    if (phase == LORA_PHASE_SCAN) {
        memset(rt->scan_result, 0, sizeof(lora_scan_result_t) * rt->table_len);
        printf("\r\n[SCAN] START total=%u rounds=%u\r\n",
               (unsigned)rt->table_len, (unsigned)round_limit);
    } else {
        const lora_scan_item_t it = *tgt;
        printf("\r\n[%s] START freq=%lu SF%u BW%s CR%s LDRO=%u syn=0x%04X rounds=%u\r\n",
               lora_phase_str(phase), (unsigned long)it.freq_hz,
               (unsigned)it.sf, lora_bw_str(it.bw), lora_cr_str(it.cr),
               (unsigned)it.ldro, (unsigned)inst->rf.sync_word, (unsigned)round_limit);
    }
    lora_rt_fire(inst);
}

/* 配置校验 + 裁剪:剔除超范围项(LLCC68 裁 SF12),计算派生量。
 * 返回 total(每轮条目数);0 表示配置无效。 */
static uint16_t lora_config_finalize(LoraInstance *inst, lora_scan_config_t *cfg) {
    if (cfg->n_group == 0 || cfg->n_group > LORA_DYN_MAX_GROUP) {
        return 0;
    }
    if (cfg->freq_step == 0 || cfg->freq_stop < cfg->freq_start) {
        return 0;
    }
    uint8_t g, s, keep;
    uint16_t total_sf = 0;
    for (g = 0; g < cfg->n_group; g++) {
        keep = 0;
        /* 裁剪:按「芯片 + 带宽」剔除不支持的 SF
         * (LLCC68: BW125->SF9, BW250->SF10, BW500->SF11;SX1262: SF12) */
        uint8_t sf_max = lora_sf_max_for(inst->chip, cfg->group[g].bw);
        for (s = 0; s < cfg->group[g].n_sf; s++) {
            uint8_t sf = cfg->group[g].sf[s];
            if (sf < LORA_SF_5 || sf > sf_max) continue;
            cfg->group[g].sf[keep++] = sf;
        }
        cfg->group[g].n_sf = keep;
        total_sf += keep;
    }
    /* 裁剪后组内为空 → 整组剔除,组间紧凑搬移 */
    keep = 0;
    for (g = 0; g < cfg->n_group; g++) {
        if (cfg->group[g].n_sf > 0) {
            if (keep != g) cfg->group[keep] = cfg->group[g];
            keep++;
        }
    }
    cfg->n_group = keep;
    if (cfg->n_group == 0 || total_sf == 0) {
        return 0;
    }
    cfg->n_freq        = (cfg->freq_stop - cfg->freq_start) / cfg->freq_step + 1;
    cfg->group_total_sf = total_sf;
    cfg->total         = (uint16_t)(cfg->n_freq * total_sf);
    if (cfg->total > LORA_DYN_MAX_ITEMS) {
        return 0;
    }
    return cfg->total;
}

/* 前置声明:lora_rt_step 推进时引用(定义在下方) */
static void lora_rt_next(LoraInstance *inst);
static void lora_tx_step(LoraInstance *inst);                /* TX 的单步处理(由 lora_rt_step 调度) */
static void lora_host_preempt_current(LoraInstance *inst);   /* 抢占清理:自然结束/STOP/启动覆盖共用 */
static uint8_t lora_chip_hw_recover(LoraInstance *inst);     /* WEDGE-RECOVER: 芯片硬复位自愈(两芯片通用,定义在下方) */

/* 命中上报(只报告命中):拼 lora_ap_hit_t 定长帧走 TCP 发送队列。
 * CAD_DETECTED 报一次(CAD 检出),RX_DONE 确认后重报一次(带实测 RSSI/SNR 与帧计数)。
 * 单点模式(MONITOR/GUARD)与 SCAN 不同:不经扫描表,直接用 tgt_item/tgt_res。 */
static void lora_report_hit(LoraInstance *inst, uint8_t phase, uint16_t idx,
                            int16_t rssi, int8_t snr, uint8_t kind) {
    ap_lora_runtime_t *rt = inst->rt;
    lora_ap_hit_t hit;
    const lora_scan_item_t it = (phase == LORA_PHASE_SCAN) ? lora_dyn_at(rt, idx) : rt->tgt_item;
    const lora_scan_result_t *res = (phase == LORA_PHASE_SCAN) ? &rt->scan_result[idx] : &rt->tgt_res;
    memset(&hit, 0, sizeof(hit));
    hit.chip        = (uint8_t)inst->chip;  /* 上位机按此区分命中来源芯片 */
    hit.kind        = kind;                    /* 1=RX 成功命中 2=CAD 命中但 RX 超时(无帧) */
    hit.phase       = phase;
    hit.idx         = idx;
    hit.freq_hz     = it.freq_hz;
    hit.sf          = (uint8_t)it.sf;
    hit.bw          = (uint8_t)it.bw;
    hit.cr          = (uint8_t)it.cr;
    hit.ldro        = (uint8_t)it.ldro;
    hit.crc         = (uint8_t)it.crc;
    hit.header      = (uint8_t)it.header;
    hit.iq          = (uint8_t)it.iq;
    hit.rssi        = rssi;
    hit.snr         = snr;
    hit.frame_cnt   = res->frame_cnt;
    hit.last_seen_ms = res->last_seen_ms;
    hit.round_cnt   = rt->round_hits;   /* 当前任务累计 RX 成功次数(每收到一帧 +1) */

    ap_lora_packet_type_t type;
    switch (phase) {
        case LORA_PHASE_MONITOR: type = AP_PACKET_MONITOR_RSP; break;
        case LORA_PHASE_GUARD:   type = AP_PACKET_GUARD_RSP;   break;
        default:                 type = AP_PACKET_CAD_RSP;     break;
    }
    EthTcpSendPacket(type, (const uint8_t *)&hit, sizeof(hit));
}

/* 通用步进:消费一次业务通知(CAD 事件 / RX 事件 / 软超时空转) */
static void lora_rt_step(LoraInstance *inst) {
    ap_lora_runtime_t *rt = inst->rt;
    static uint8_t s_cad_to_cnt[2] = {0, 0};   /* 连续 CAD 软超时计数 [0]=SX [1]=LC */
    if (rt == NULL || !rt->running) {
        return;
    }
    /* TX 与 SCAN/MONITOR/GUARD 同属一个状态机:每次唤醒推进一步 */
    if (rt->phase == LORA_PHASE_TX) {
        lora_tx_step(inst);
        return;
    }
    uint16_t cur_idx;
    lora_scan_result_t *res;
    if (rt->phase == LORA_PHASE_SCAN) {
        /* --- SCAN:游标指向动态表项,结果落在扫描表 --- */
        cur_idx = rt->table_idx;
        res = &rt->scan_result[cur_idx];
    } else {
        /* --- MONITOR/GUARD:固定单点,结果落在独立槽 tgt_res,不经扫描表 --- */
        cur_idx = 0;
        res = &rt->tgt_res;
    }
    const char *pname = lora_phase_str(rt->phase);

    /* 软超时兜底:业务任务超时空转时 irq_status==0(没有新事件) */
    if (inst->irq_status == 0) {
        if (rt->radio == LORA_RADIO_RX) {
            /* 命中后 RX 确认窗一直没收到帧:算本轮探测结束,推进。
             * 软超时(irq_status==0)也要上报,否则 UI 会漏掉"CAD 过但没解出"的记录。 */
            printf("[%s] idx=%u RX WAIT TIMEOUT\r\n", pname, (unsigned)cur_idx);
            res->last_seen_ms = HAL_GetTick();
            lora_report_hit(inst, (uint8_t)rt->phase, cur_idx, 0, 0, 2);
            lora_rt_next(inst);
        } else if (rt->radio == LORA_RADIO_CAD) {
            /* CAD 事件丢失:回读芯片取证 + 重发当前项(不推进避免漏扫)。
             * 连续 5 次软超时视为芯片 CAD 引擎楔死,两芯片均自动硬复位自愈。 */
            s_cad_to_cnt[inst->chip]++;
            if (s_cad_to_cnt[inst->chip] <= 3 || s_cad_to_cnt[inst->chip] % 10 == 0) {
                uint8_t  st8 = 0xFF;
                uint16_t fl  = 0xFFFF, de = 0xFFFF;
                if (inst->chip == LORA_CHIP_LLCC68) {
                    llcc68_get_status((llcc68_handle_t *)inst->context, &st8);
                    llcc68_get_irq_status((llcc68_handle_t *)inst->context, &fl);
                    llcc68_get_device_errors((llcc68_handle_t *)inst->context, &de);
                } else {
                    sx1262_get_status((sx1262_handle_t *)inst->context, &st8);
                    sx1262_get_irq_status((sx1262_handle_t *)inst->context, &fl);
                }
                printf("[%s] idx=%u CAD TIMEOUT x%u st=0x%02X(mode=%u) flags=0x%04X devErr=0x%04X\r\n",
                       pname, (unsigned)cur_idx, (unsigned)s_cad_to_cnt[inst->chip],
                       st8, (unsigned)((st8 >> 4) & 0x07), fl, de);
            }
            if (s_cad_to_cnt[inst->chip] == 5) {
                printf("[%s] idx=%u CAD dead x5 -> hw recover chip=%u\r\n",
                       pname, (unsigned)cur_idx, (unsigned)inst->chip);
                lora_chip_hw_recover(inst);
            }
            lora_rt_fire(inst);
        }
        return;
    }

    /* 事件到达:连续 CAD 超时计数清零 */
    s_cad_to_cnt[inst->chip] = 0;

    if (rt->radio == LORA_RADIO_CAD) {
        /* --- CAD 事件回来了 --- */
        const lora_scan_item_t it = (rt->phase == LORA_PHASE_SCAN)
                                      ? lora_dyn_at(rt, cur_idx) : rt->tgt_item;
        res->tried = 1;
        if (inst->irq_status & LORA_IRQ_CAD_DETECTED) {
            res->found = 1;
            res->last_seen_ms = HAL_GetTick();
            /* 注意:命中次数统一在 RX_DONE 里加(CAD 只筛信道,不算命中)。 */
            /* CAD 阶段没有包,packet RSSI/SNR 是上一次的残留值,这里不取;
             * 真值等 RX_DONE 后再读。 */
            printf("[%s] idx=%u HIT SF%u BW%s CR%s @%luHz (CAD)\r\n",
                   pname, (unsigned)cur_idx,
                   (unsigned)it.sf,
                   lora_bw_str(it.bw),
                   lora_cr_str(it.cr),
                   (unsigned long)it.freq_hz);
            /* CAD 只是内部筛选:检出后切 RX 确认,上报统一放在 RX_DONE 分支。 */
            /* 命中 -> 切 RX 收一包做确认(任意帧即可) */
            if (lora_start_rx(inst) == 0) {
                rt->radio = LORA_RADIO_RX;
            } else {
                lora_rt_next(inst);   /* 物理失败直接走下一步 */
            }
        } else {
            /* 未命中:打印当前项信息(与开始探测同格式,便于核对遍历顺序) */
            printf("[%s] idx=%u NONE SF%u BW%s CR%s @%luHz\r\n",
                   pname, (unsigned)cur_idx,
                   (unsigned)it.sf,
                   lora_bw_str(it.bw),
                   lora_cr_str(it.cr),
                   (unsigned long)it.freq_hz);
            lora_rt_next(inst);       /* 未命中直接推进 */
        }
    } else if (rt->radio == LORA_RADIO_RX) {
        /* --- RX 确认窗收尾(RX_DONE 或 CRC_ERR/TIMEOUT) --- */
        if (inst->irq_status & LORA_IRQ_RX_DONE) {
            res->frame_cnt++;                 /* 该频点收到的帧数 */
            rt->round_hits++;                 /* 真正的命中次数:RX 成功 +1(快照 hits 数据源) */
            res->rssi = lora_get_rssi(inst);
            res->snr  = lora_get_snr(inst);
            res->last_seen_ms = HAL_GetTick();
            printf("[%s] idx=%u RX frame len=%u data=%.*s\r\n",
                   pname, (unsigned)cur_idx, (unsigned)inst->rx_len,
                   (inst->rx_len < 16 ? inst->rx_len : 16), (const char *)inst->rx_active_buf);
            /* 确认到帧:以实测 RSSI/SNR 上报(最终可信值) */
            lora_report_hit(inst, (uint8_t)rt->phase, cur_idx, res->rssi, res->snr, 1);
        } else {
            /* CAD 已过、但 RX 窗内没收到帧(超时/CRC/头错):也上报一条。
             * kind=2 表示"疑似命中,未解出";RSSI/SNR 无包可读,置 0。 */
            printf("[%s] idx=%u RX done(no frame)\r\n", pname, (unsigned)cur_idx);
            res->last_seen_ms = HAL_GetTick();
            lora_report_hit(inst, (uint8_t)rt->phase, cur_idx, 0, 0, 2);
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
        /* 上位机逐命令驱动:模式自然结束只停不停带,并上报一次汇总快照 */
        lora_ap_stat_t st;
        lora_host_fill_stat(inst, 1, &st); /* 1=模式结束汇总 */
        EthTcpSendPacket(AP_PACKET_TASK_FINISHED, (const uint8_t *)&st, sizeof(st));
        /* 结束清理与 STOP/TX_STOP 对齐(旧版只清 runtime 字段,是切换卡死根因):
         * 不回 STANDBY、不清残留事件/通知的话,IDLE 分支会拿残留事件误重挂
         * 连续 RX,芯片长期挂 RX,后续 TX 在非 STANDBY 态写参数 -> SPI 竞争卡死 */
        lora_host_preempt_current(inst);
                return;
    }
    switch (rt->phase) {
        case LORA_PHASE_SCAN:
            rt->test_stage = 1;
            lora_rt_run(inst, LORA_PHASE_MONITOR, &s_test_tgt, TEST_MONITOR_ROUNDS);
            break;
        case LORA_PHASE_MONITOR:
            rt->test_stage = 2;
            lora_rt_run(inst, LORA_PHASE_GUARD, &s_test_tgt, TEST_GUARD_ROUNDS);
            break;
        case LORA_PHASE_GUARD:
            rt->test_stage = 0;
            lora_rt_run(inst, LORA_PHASE_SCAN, NULL, rt->dyn_cfg.exec_times);   /* 回 SCAN,再来一圈 */
            break;
        default:
            rt->running = 0;
            rt->radio   = LORA_RADIO_IDLE;
            rt->phase   = LORA_PHASE_IDLE;
            break;
    }
}

/* 统一推进策略:三种模式在此分歧。
 * SCAN:游标推进,扫完 1 轮计轮(round_limit=cfg.exec_times),到上限走测试编排;
 * MONITOR:计数,到上限走编排;GUARD:计数,round_limit=0 时无限,测试给有限值验收循环。 */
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
                /* 一轮全表扫完:计轮,未到 exec_times 则清零游标再来一圈 */
                rt->table_idx = 0;
                rt->round_cnt++;
                printf("SCAN ROUND#%u done\r\n", (unsigned)rt->round_cnt);
                if (rt->round_limit > 0 && rt->round_cnt >= rt->round_limit) {
                    uint16_t hits = 0;
                    for (uint16_t i = 0; i < rt->table_len; i++) {
                        if (rt->scan_result[i].found) {
                            hits++;
                        }
                    }
                    printf("SCAN DONE hits=%u/%u rounds=%u\r\n",
                           (unsigned)hits, (unsigned)rt->table_len,
                           (unsigned)rt->round_cnt);
                    lora_rt_test_transition(inst);
                } else {
                    lora_rt_fire(inst);   /* 下一轮从 0 开始 */
                }
            }
            break;
        }
        case LORA_PHASE_MONITOR: {
            rt->round_cnt++;
            if (rt->round_limit > 0 && rt->round_cnt >= rt->round_limit) {
                printf("MONITOR DONE rounds=%u freq=%lu\r\n",
                       (unsigned)rt->round_cnt, (unsigned long)rt->tgt_item.freq_hz);
                lora_rt_test_transition(inst);
            } else {
                lora_rt_fire(inst);   /* 还是固定单点项 */
            }
            break;
        }
        case LORA_PHASE_GUARD: {
            rt->round_cnt++;
            if (rt->round_limit > 0 && rt->round_cnt >= rt->round_limit) {
                printf("GUARD DONE rounds=%u freq=%lu\r\n",
                       (unsigned)rt->round_cnt, (unsigned long)rt->tgt_item.freq_hz);
                lora_rt_test_transition(inst);
            } else {
                lora_rt_fire(inst);   /* 还是固定单点项,永不停止 */
            }
            break;
        }
        default:
            break;
    }
}

/* 启动一轮全表扫描:轮数 = 配置里下发的 exec_times(CAD 执行次数即全表遍历轮数)。
 * 结束由测试编排决定是否切 MONITOR。 */
void lora_rt_scan_start(LoraInstance *inst) {
    ap_lora_runtime_t *rt = inst->rt;
    if (rt != NULL) {
        rt->test_stage = 0;
        lora_rt_run(inst, LORA_PHASE_SCAN, NULL, rt->dyn_cfg.exec_times);
    }
}

/* 重点监测:固定单点项跑有限轮数,到达后停止(不含自动编排时) */
void lora_rt_monitor_start(LoraInstance *inst, const lora_scan_item_t *tgt, uint16_t rounds) {
    lora_rt_run(inst, LORA_PHASE_MONITOR, tgt, rounds);
}

/* 控守:固定单点项长期值守(round_limit=0 = 无限轮) */
void lora_rt_guard_start(LoraInstance *inst, const lora_scan_item_t *tgt) {
    lora_rt_run(inst, LORA_PHASE_GUARD, tgt, 0);
}

/* 模拟上位机下发扫描参数并启动 CAD 盲扫(作为新链路起点)。
 * 暂未接 TCP:此函数内临时构造一份与真实上位机等价的配置,
 * 走与真实下发完全相同的入口(填充 -> 裁剪校验 -> 载入 runtime),再启动 SCAN。
 * 目的是先跑通:"参数下发 -> 裁剪 -> 动态展开 -> 状态机驱动" 整条链路。
 *
 * 遍历顺序(与已确认规则一致):
 *   外层 = BW 分组 -> 中层 = 组内 SF -> 里层 = 频率(最内层步进)。
 * 以下配置展开项数:
 *   组0 BW125:SF6..SF12(7 个) -> LLCC68 BW125 只到 SF9,裁掉 SF10/11/12 剩 4 个;
 *   组1 BW500:SF6..SF8(3 个);
 *   每 SF 频点数 n_freq = (443.125M-433.125M)/1M+1 = 11;
 * 合计 total = (6+3)*11 = 99 项/轮;exec_times=1 即每项 CAD 探测 1 次。 */
void lora_sim_host_scan_start(LoraInstance *inst) {
    lora_scan_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));

    /* ---- 频率与步进(最内层维度) ---- */
    cfg.freq_start = 433125000U;   /* 起始 433.125MHz */
    cfg.freq_stop  = 443125000U;   /* 终止 443.125MHz(步进 1M,11 点) */
    cfg.freq_step  = 1000000U;

    /* ---- CAD 执行次数 = 全表遍历轮数 ---- */
    cfg.exec_times = 1;

    /* ---- 带宽分组 + 组内 SF 集合 ---- */
    cfg.group[0].bw   = LORA_BW_125K;   /* 组0:BW125,SF6..SF12(SF12 会被裁剪) */
    cfg.group[0].n_sf = 7;
    cfg.group[0].sf[0] = LORA_SF_6;  cfg.group[0].sf[1] = LORA_SF_7;
    cfg.group[0].sf[2] = LORA_SF_8;  cfg.group[0].sf[3] = LORA_SF_9;
    cfg.group[0].sf[4] = LORA_SF_10; cfg.group[0].sf[5] = LORA_SF_11;
    cfg.group[0].sf[6] = LORA_SF_12; /* 超范围,LLCC68 裁剪剔除 */

    cfg.group[1].bw   = LORA_BW_500K;   /* 组1:BW500,SF6..SF8 */
    cfg.group[1].n_sf = 3;
    cfg.group[1].sf[0] = LORA_SF_6; cfg.group[1].sf[1] = LORA_SF_7;
    cfg.group[1].sf[2] = LORA_SF_8;
    cfg.n_group = 2;

    /* CAD 门限/超时由芯片级 CAD_CFG_REQ 配置(LoraInit 已写默认值),此处不再下发 */

    /* ---- 裁剪校验(与真实上位机同一入口) ---- */
    uint16_t total = lora_config_finalize(inst, &cfg);
    if (total == 0) {
        printf("[SIM-HOST] config invalid\r\n");
        return;
    }

    printf("[SIM-HOST] scan cfg: n_group=%u total=%u/round exec=%u "
           "freq=%lu~%lu step=%lu\r\n",
           (unsigned)cfg.n_group, (unsigned)total, (unsigned)cfg.exec_times,
           (unsigned long)cfg.freq_start, (unsigned long)cfg.freq_stop,
           (unsigned long)cfg.freq_step);
    for (uint8_t g = 0; g < cfg.n_group; g++) {
        printf("[SIM-HOST]   group%u BW%s SF[", (unsigned)g, lora_bw_str(cfg.group[g].bw));
        for (uint8_t s = 0; s < cfg.group[g].n_sf; s++) {
            printf(" %u", (unsigned)cfg.group[g].sf[s]);
        }
        printf(" ]\r\n");
    }

    /* ---- 载入 runtime 并启动 SCAN(状态机驱动) ---- */
    inst->rt->dyn_cfg   = cfg;
    inst->rt->table_len = total;
    lora_rt_scan_start(inst);
}

/* ============================ 上位机命令入口(TcpDataProcess 分发调用) ============================
 * 三组独立定长载荷:CAD_CFG_REQ(芯片级 CAD 参数)、CAD_REQ(SCAN 动态扫描)、
 * MONITOR/GUARD_REQ(单点完整参数,不经动态表)。所有拒绝路径 result=1 + err_code,
 * 接受路径 result=0(快照 running=1)。快照统一由 lora_host_fill_stat 回填,
 * 应答 RSP 由调用方(TCP 处理任务)补 AP_HEADER 发出。 */

/* TX 快照:TX_RSP / TX_STOP_RSP 共用。
 * running 反映所选芯片 runtime 的 TX 状态;tx_total 用该芯片自己的累计(每芯片独立)。 */
static void lora_host_fill_tx_stat(LoraInstance *inst, uint8_t kind, lora_ap_tx_stat_t *st) {
    ap_lora_runtime_t *rt = inst != NULL ? inst->rt : NULL;
    memset(st, 0, sizeof(*st));
    st->chip     = inst != NULL ? (uint8_t)inst->chip : 0xFF; /* 0xFF=未知 */
    st->kind     = kind;
    st->result   = 1;                      /* 默认拒绝,接受路径覆盖为 0 */
    st->running  = (rt != NULL && rt->phase == LORA_PHASE_TX && rt->running) ? 1 : 0;
    st->err_code = 0;
    st->tx_total = rt != NULL ? rt->tx_total : 0;
    st->tick_ms  = HAL_GetTick();
}

/* TX 参数补全:interval_ms=0 时用默认 200ms */
static uint16_t lora_tx_interval(const lora_ap_tx_req_t *req) {
    return req->interval_ms != 0 ? req->interval_ms : 200;
}

/* 抢占停止该芯片当前任务(CAD 类或 TX 均可),runtime 回 IDLE + 硬件回 STANDBY +
 * 清残留事件 + 清 IRQ 任务残留通知。所有"下发即覆盖"的启动入口(TX_REQ/CAD_REQ/
 * MONITOR/GUARD)统一走这里,保证新任务起跑前芯片处于干净状态:
 *  - 不清残留事件的话,IDLE 分支会拿旧事件误重挂连续 RX,芯片长期挂 RX;
 *  - 芯片挂 RX 时 lora_send/lora_apply_config 在非 STANDBY 态写调制参数,
 *    与 IRQ 任务的 SPI 读交叉竞争 -> 上一版"切换卡死"的直接根源。 */
static void lora_host_preempt_current(LoraInstance *inst) {
    ap_lora_runtime_t *rt = inst->rt;
    rt->running = 0;
    rt->radio   = LORA_RADIO_IDLE;
    rt->phase   = LORA_PHASE_IDLE;
    lora_set_idle(inst);               /* 中断芯片上挂起的 CAD/RX/TX */
    inst->irq_status = 0;              /* 清残留事件,防 IDLE 长听分支误消费 */
    ulTaskNotifyValueClear(inst->chip == LORA_CHIP_SX1262
                            ? Sx1262IrqTaskHandle : Llcc68IrqTaskHandle,
                            0xFFFFFFFF);
}

/* 启动持续发送:校验参数 -> 写芯片(数据+调制参数) -> runtime 置 phase=TX/running=1,
 * 由该芯片自己的 LoraChipTask(lora_tx_step)按 TX_DONE 节拍持续发。
 * 抢占语义:若该芯片正在跑 CAD 类任务(SCAN/
 * MONITOR/GUARD),先自动 stop 旧任务再启动 TX(与上位机"下发即覆盖"一致)。
 * 校验集中放头部:任一非法直接置 err 统一走拒绝 return(不再中途散落 return),
 * 拒绝路径只填充快照一次(result=1 + err_code)。 */
void lora_host_tx_start(LoraInstance *inst, const lora_ap_tx_req_t *req, lora_ap_tx_stat_t *st) {
    ap_lora_runtime_t *rt = inst != NULL ? inst->rt : NULL;
    uint8_t err = 0;
    if (inst == NULL || rt == NULL) {
        err = 5;                           /* 无效芯片号 / 无 runtime(与 CAD 等一致) */
    } else if (req == NULL || req->payload_len == 0 || req->payload_len > LORA_TX_PAYLOAD_MAX) {
        err = 1;                           /* 缺请求 / 负载长度非法 */
    } else if (req->freq_hz == 0 || req->sf < LORA_SF_5 ||
               req->sf > lora_sf_max_for(inst->chip, (lora_bw_t)req->bw) ||
               (req->bw != LORA_BW_125K && req->bw != LORA_BW_250K && req->bw != LORA_BW_500K) ||
               (req->cr < LORA_CR_4_5 || req->cr > LORA_CR_4_8)) {
        err = 1;                           /* 调制参数非法 */
    }
    if (err != 0) {
        lora_host_fill_tx_stat(inst, 0, st);  /* 拒绝快照(result 默认=1) */
        st->err_code = err;
        return;
    }

    /* 抢占:该芯片正在跑 CAD 类任务(SCAN/MONITOR/GUARD)时先停旧任务
     * (同芯片重复 TX_REQ 不抢占,直接覆盖参数,不打断在途那一包) */
    if (rt->running && rt->phase != LORA_PHASE_TX) {
        lora_host_preempt_current(inst);
        printf("TX preempt stop old phase\r\n");
    }
    /* 同芯片重复 TX_REQ:直接覆盖(旧 TX 数据换新,不重复发包计数外动作) */

    /* 把上位机唯一指定的参数+数据落芯片(按实例的参数分组) */
    inst->rf.freq_hz         = req->freq_hz;
    inst->rf.tx_dbm          = req->tx_dbm;
    /* LC 模块发射链路带载能力不足(实测 >=-3dBm 的 PA 电流会让芯片模拟前端
     * 永久性楔死,CAD/DIO1 引擎全灭,只能靠硬复位恢复;详见 2026-11-30 排障记录)。
     * 实测 -9/-6dBm 安全且能上天,-3dBm 即触发,故固件侧钳制保护。 */
    {
        int8_t dbm_max = (inst->chip == LORA_CHIP_LLCC68) ? LORA_LC_TX_DBM_MAX
                                                          : LORA_SX_TX_DBM_MAX;
        if (inst->rf.tx_dbm > dbm_max) {
            printf("%s TX power clamp %d -> %d dBm (board TX path marginal)\r\n",
                   (inst->chip == LORA_CHIP_LLCC68) ? "LC" : "SX",
                   (int)inst->rf.tx_dbm, (int)dbm_max);
            inst->rf.tx_dbm = dbm_max;
        }
    }
    inst->rf.sync_word       = LORA_SYNC_WORD;
    inst->pkt.preamble_len   = LORA_PREAMBLE_SYMBOLS;
    inst->pkt.header         = (lora_header_t)(req->header ? LORA_HEADER_IMPLICIT : LORA_HEADER_EXPLICIT);
    inst->pkt.payload_len    = req->payload_len;
    inst->pkt.crc            = (lora_crc_t)(req->crc ? LORA_CRC_ENABLE : LORA_CRC_DISABLE);
    inst->pkt.iq             = (lora_iq_t)(req->iq ? LORA_IQ_INVERTED : LORA_IQ_NORMAL);
    inst->mod.sf             = (lora_sf_t)req->sf;
    inst->mod.bw             = (lora_bw_t)req->bw;
    inst->mod.cr             = (lora_cr_t)req->cr;
    inst->mod.ldro           = (lora_ldro_t)(req->ldro ? LORA_LDRO_ENABLE : LORA_LDRO_DISABLE);

    /* 登记到本芯片 runtime 的 TX 槽,由本芯片 LoraChipTask 的 lora_tx_step 持续发 */
    rt->phase           = LORA_PHASE_TX;
    rt->running         = 1;
    rt->radio           = LORA_RADIO_IDLE;   /* 首包由 lora_tx_step 立即发出 */
    rt->tx_sent_ms      = 0;
    rt->tx_payload_len  = req->payload_len;
    rt->tx_interval_ms  = lora_tx_interval(req);
    memset(rt->tx_payload, 0, LORA_TX_PAYLOAD_MAX);
    memcpy(rt->tx_payload, req->payload, LORA_TX_PAYLOAD_MAX);

    /* 唤醒该芯片的业务任务:它可能还阻塞在 IDLE 的 portMAX_DELAY 上。
     * 不主动踢一下,要等第一包 TX_DONE 才可能被中断唤醒,而第一包还没发。 */
    if (inst->task != NULL) {
        xTaskNotifyGive((TaskHandle_t)inst->task);
    }

    printf("TX start chip=%u freq=%lu SF%u BW%u CR%u len=%u tx_total=%u\r\n",
           (unsigned)inst->chip, (unsigned long)req->freq_hz, (unsigned)req->sf,
           (unsigned)req->bw, (unsigned)req->cr, (unsigned)req->payload_len,
           (unsigned)rt->tx_total);
    lora_host_fill_tx_stat(inst, 0, st);   /* 补拍:反映 running=1 */
    st->result = 0;
}

/* 停止持续发送:runtime 回 IDLE,回 STOP 快照(带该芯片累计总包数) */
void lora_host_tx_stop(LoraInstance *inst, lora_ap_tx_stat_t *st) {
    ap_lora_runtime_t *rt = inst != NULL ? inst->rt : NULL;
    if (rt != NULL && rt->phase == LORA_PHASE_TX) {
        printf("TX stop chip=%u total=%u\r\n",
               (unsigned)inst->chip, (unsigned)rt->tx_total);
        lora_host_preempt_current(inst);   /* 统一清理:STANDBY + 清残留事件/通知 */
        if (inst->task != NULL) {
            xTaskNotifyGive((TaskHandle_t)inst->task);   /* 立即唤醒 TX 循环检查退出 */
        }
    }
    lora_host_fill_tx_stat(inst, 0, st);   /* 补拍:running=0 */
    st->result = 0;
}

void lora_host_fill_stat(LoraInstance *inst, uint8_t kind, lora_ap_stat_t *st) {
    ap_lora_runtime_t *rt = inst != NULL ? inst->rt : NULL;
    memset(st, 0, sizeof(*st));
    st->chip        = inst != NULL ? (uint8_t)inst->chip : 0xFF; /* 0xFF=未知 */
    st->kind        = kind;
    /* phase 直接透传内部枚举:0=IDLE 1=SCAN 2=MONITOR 3=GUARD 4=TX。
     * TX 也走通用快照原位上报,TX 专属详情仍看 tx_stat 载荷。 */
    st->phase       = rt != NULL ? (uint8_t)rt->phase : 0;
    st->running     = (rt != NULL && rt->running) ? 1 : 0;
    st->table_len   = rt != NULL ? rt->table_len : 0;
    st->round_cnt   = rt != NULL ? rt->round_cnt : 0;
    st->round_limit = rt != NULL ? rt->round_limit : 0;
    st->hits        = rt != NULL ? rt->round_hits : 0;   /* RX 成功总次数(CAD 不计) */
    st->cur_idx     = (rt != NULL && rt->phase == LORA_PHASE_SCAN) ? rt->table_idx : 0;
    st->tick_ms     = HAL_GetTick();
}

/* CAD 参数配置:作用于所选芯片实例,该芯片后续所有 CAD 相关任务
 * (SCAN/MONITOR/GUARD)全部沿用它。直接落 inst->cad 分组,
 * 下一发 CAD 即生效;不启动任何任务。 */
void lora_host_cad_cfg_start(LoraInstance *inst, const lora_ap_cad_cfg_req_t *req, lora_ap_stat_t *st) {
    uint8_t err = 0;
    if (req == NULL) {
        err = 1;                           /* 配置非法 */
    } else if (req->cad_symb_nb > LORA_CAD_SYMBOL_16) {
        err = 1;                           /* CAD 符号数越界 */
    }
    if (err != 0) {
        lora_host_fill_stat(inst, 0, st);  /* 拒绝快照 */
        st->result   = 1;
        st->err_code = err;
        return;
    }
    /* 落所选芯片的 CAD 分组(与 LoraDevice 分组完全一致,SCAN/MONITOR/GUARD 复用) */
    inst->cad.symbol_num = (lora_cad_sym_t)req->cad_symb_nb;
    inst->cad.det_peak   = req->cad_det_peak;
    inst->cad.det_min    = req->cad_det_min;
    inst->cad.timeout    = req->cad_timeout;
    if (inst->rt != NULL) {
        inst->rt->tgt_item.cad_sym = inst->cad.symbol_num;   /* 已在跑的单点任务下一发即套用 */
    }
    printf("CAD_CFG chip=%u sym=%u peak=%u min=%u timeout=%lu\r\n",
           (unsigned)inst->chip, (unsigned)req->cad_symb_nb,
           (unsigned)req->cad_det_peak, (unsigned)req->cad_det_min,
           (unsigned long)req->cad_timeout);
    lora_host_fill_stat(inst, 0, st);      /* 成功快照 */
    st->result = 0;
}

/* CAD 盲扫:与模拟下发同一入口(finalize 裁剪校验 + 载入 runtime)。
 * 决策点:拒绝 exec_times=0(无限轮只有控守允许)。
 * 校验集中放头部:req 空 / 表空 / 轮数非法统一走拒绝 return(单点填充快照)。 */
void lora_host_cad_start(LoraInstance *inst, const lora_ap_cad_req_t *req, lora_ap_stat_t *st) {
    lora_scan_config_t cfg = {0};
    uint16_t total = 0;
    uint8_t  err   = 0;
    if (req == NULL) {
        err = 1;                           /* 配置非法 */
    } else {
        cfg   = req->cfg;
        total = lora_config_finalize(inst, &cfg);
        if (total == 0) {
            err = 1;
        } else if (cfg.exec_times == 0) {
            err = 2;                       /* 拒绝:SCAN 不允许无限轮(仅 GUARD 可) */
        }
    }
    if (err != 0) {
        lora_host_fill_stat(inst, 0, st);  /* 拒绝快照 */
        st->result   = 1;
        st->err_code = err;
        return;
    }
    /* 抢占:该芯片正在跑 TX 时先停旧 TX(与 lora_host_tx_start 抢占 CAD 类任务
     * 对称;CAD 类任务互相覆盖时同样先清干净,防旧任务残留事件污染新状态机) */
    if (inst->rt->running) {
        lora_host_preempt_current(inst);
        printf("CAD preempt stop old phase\r\n");
    }
    /* 裁剪后的配置落 runtime,启动 SCAN */
    inst->rt->dyn_cfg   = cfg;
    inst->rt->table_len = total;
    lora_rt_scan_start(inst);
    lora_host_fill_stat(inst, 0, st);      /* 成功快照:此刻 running=1/phase=SCAN */
    st->result = 0;
}

/* MONITOR/GUARD 共用参数校验:完整单点参数集 + 执行次数。
 * 返回 0 合法;非 0 为 err_code(1=参数非法,4=轮数为0)。 */
static uint8_t lora_mg_req_validate(LoraInstance *inst, const lora_ap_mg_req_t *req, uint8_t is_guard) {
    if (req == NULL) {
        return 1;
    }
    if (req->freq_hz == 0 ||
        req->sf < LORA_SF_5 ||
        req->sf > lora_sf_max_for(inst->chip, (lora_bw_t)req->bw) ||
        (req->bw != LORA_BW_125K && req->bw != LORA_BW_250K && req->bw != LORA_BW_500K) ||
        (req->cr < LORA_CR_4_5 || req->cr > LORA_CR_4_8) ||
        req->ldro > 1 || req->header > 1 || req->iq > 1 || req->crc > 1 ||
        req->pkt_len == 0 || req->pkt_len > LORA_TX_PAYLOAD_MAX) {
        return 1;                          /* 参数非法 */
    }
    if (!is_guard && req->exec_times == 0) {
        return 4;                          /* MONITOR 必须有限轮数 */
    }
    return 0;
}

/* 重点监测:固定单点跑有限轮数。上位机直接下发完整参数集(freq/sf/bw/cr/
 * ldro/header/iq/sync_word/crc/pkt_len/exec_times),不再依赖 lock_idx 或动态表。
 * 校验集中放头部:lora_mg_req_validate 返回非 0 统一走拒绝 return(单点填充快照)。 */
void lora_host_monitor_start(LoraInstance *inst, const lora_ap_mg_req_t *req, lora_ap_stat_t *st) {
    uint8_t err = lora_mg_req_validate(inst, req, 0);
    if (err != 0) {
        lora_host_fill_stat(inst, 0, st);  /* 拒绝快照 */
        st->result   = 1;
        st->err_code = err;
        return;
    }
    lora_scan_item_t tgt = lora_build_fixed_item(req);
    tgt.cad_sym          = inst->cad.symbol_num;    /* 沿用芯片级 CAD 符号数(CAD_CFG_REQ 下发) */
    inst->rf.sync_word   = req->sync_word;
    if (inst->rt != NULL) {
        inst->rt->tgt_res = (lora_scan_result_t){0};   /* 清单点结果槽 */
    }
    if (inst->rt->running) {                       /* 抢占旧任务(含 TX),起跑前清干净 */
        lora_host_preempt_current(inst);
    }
    lora_rt_monitor_start(inst, &tgt, req->exec_times);
    lora_host_fill_stat(inst, 0, st);      /* 成功快照:running=1/phase=MONITOR */
    st->result = 0;
}

/* 控守:固定单点长期值守,exec_times=0 允许无限轮(控守专属)。
 * 校验集中放头部:lora_mg_req_validate 返回非 0 统一走拒绝 return(单点填充快照)。 */
void lora_host_guard_start(LoraInstance *inst, const lora_ap_mg_req_t *req, lora_ap_stat_t *st) {
    uint8_t err = lora_mg_req_validate(inst, req, 1);
    if (err != 0) {
        lora_host_fill_stat(inst, 0, st);  /* 拒绝快照 */
        st->result   = 1;
        st->err_code = err;
        return;
    }
    lora_scan_item_t tgt = lora_build_fixed_item(req);
    tgt.cad_sym          = inst->cad.symbol_num;    /* 沿用芯片级 CAD 符号数(CAD_CFG_REQ 下发) */
    inst->rf.sync_word   = req->sync_word;
    if (inst->rt != NULL) {
        inst->rt->tgt_res = (lora_scan_result_t){0};   /* 清单点结果槽 */
    }
    if (inst->rt->running) {                       /* 抢占旧任务(含 TX),起跑前清干净 */
        lora_host_preempt_current(inst);
    }
    lora_rt_guard_start(inst, &tgt);
    lora_host_fill_stat(inst, 0, st);      /* 成功快照:running=1/phase=GUARD */
    st->result = 0;
}

/* 停止:中断当前挂起的 CAD/RX,停表回 IDLE,快照反映停止时刻统计(decision: STOP 带当前统计快照)。 */
void lora_host_stop(LoraInstance *inst, lora_ap_stat_t *st) {
    ap_lora_runtime_t *rt = inst != NULL ? inst->rt : NULL;
    if (rt != NULL && rt->running) {
        lora_host_preempt_current(inst);   /* 统一清理:STANDBY + 清残留事件/通知 */
    }
    lora_host_fill_stat(inst, 0, st);
    st->result = 0;
}

/* 看门狗周期诊断:一条打印带全所有卡死判据。
 * exti 不涨     -> DIO1 无边沿(芯片没进 CAD/标志卡死) ;
 * read 不涨     -> IRQ 任务死(通知丢失或 SPI 卡死,看两条是否分开判断);
 * run/ph/rd/irq -> 业务状态机与事件位是否错位 */
void lora_diag_print(void) {
    BaseType_t lc_irq_st  = Llcc68IrqTaskHandle != NULL ? eTaskGetState((TaskHandle_t)Llcc68IrqTaskHandle) : (BaseType_t)-1;
    BaseType_t sx_irq_st  = Sx1262IrqTaskHandle != NULL ? eTaskGetState((TaskHandle_t)Sx1262IrqTaskHandle) : (BaseType_t)-1;
    BaseType_t lc_biz_st  = s_llcc68_inst.task != NULL ? eTaskGetState((TaskHandle_t)s_llcc68_inst.task) : (BaseType_t)-1;
    /* eTaskState: 0=Running 1=Ready 2=Blocked 3=Suspended 4=Deleted 5=Invalid
     * exti2:分芯片 EXTI 计数,dio:两芯片 DIO1 引脚电平(1=高,挂起事件未清则卡高) */
    printf("[DIAG] tick=%lu exti=%lu(%lu/%lu) dio=%u/%u rxok=%lu storm=0x%lX(%lu) | sx run=%u ph=%u rd=%u irq=0x%X rdN=%lu irqSt=%d | lc run=%u ph=%u rd=%u irq=0x%X rdN=%lu irqSt=%d bizSt=%d lcHWM=%lu irqHWM=%lu\r\n",
           (unsigned long)HAL_GetTick(), (unsigned long)g_exti_cnt,
           (unsigned long)g_diag_exti_cnt[0], (unsigned long)g_diag_exti_cnt[1],
           (unsigned)HAL_GPIO_ReadPin(SX_IQ_GPIO_Port, SX_IQ_Pin),
           (unsigned)HAL_GPIO_ReadPin(LC_IQ_GPIO_Port, LC_IQ_Pin),
           (unsigned long)g_rx_ok,
           (unsigned long)g_diag_storm_flags, (unsigned long)g_diag_storm_edges,
           (unsigned)s_sx1262_rt.running, (unsigned)s_sx1262_rt.phase, (unsigned)s_sx1262_rt.radio,
           (unsigned)s_sx1262_inst.irq_status, (unsigned long)g_diag_irq_read_cnt[0], (int)sx_irq_st,
           (unsigned)s_llcc68_rt.running, (unsigned)s_llcc68_rt.phase, (unsigned)s_llcc68_rt.radio,
           (unsigned)s_llcc68_inst.irq_status, (unsigned long)g_diag_irq_read_cnt[1], (int)lc_irq_st,
           (int)lc_biz_st,
           s_llcc68_inst.task != NULL ? (unsigned long)uxTaskGetStackHighWaterMark2((TaskHandle_t)s_llcc68_inst.task) : 0UL,
           Llcc68IrqTaskHandle != NULL ? (unsigned long)uxTaskGetStackHighWaterMark2((TaskHandle_t)Llcc68IrqTaskHandle) : 0UL);
    /* 芯片级取证:LC 报告 GetStatus(mode nibble + cmd status) 与片上挂起 IRQ 标志。
     * mode: 2=STANDBY_RC 3=STANDBY_XOSC 4=FS 5=RX 6=TX;cmdStatus: 1=RFU 2=数据可用 3=命令超时 4=命令处理错误 5=命令执行失败 6=TX 完成 */
    {
        uint8_t  lc_st = 0xFF;
        uint16_t lc_irq = 0xFFFF, lc_de = 0xFFFF;
        llcc68_get_status((llcc68_handle_t *)s_llcc68_inst.context, &lc_st);
        llcc68_get_irq_status((llcc68_handle_t *)s_llcc68_inst.context, &lc_irq);
        llcc68_get_device_errors((llcc68_handle_t *)s_llcc68_inst.context, &lc_de);
        /* EXTI 取证:PC12=LC DIO1。IMR bit12=中断使能,PR bit12=挂起(未清的边沿) */
        printf("[DIAG-LCCHIP] st=0x%02X(mode=%u cmd=%u) irqFlags=0x%04X devErr=0x%04X EXTI_IMR12=%lu EXTI_PR12=%lu\r\n",
               lc_st, (unsigned)((lc_st >> 4) & 0x07), (unsigned)(lc_st & 0x0E) >> 1,
               lc_irq, lc_de,
               (unsigned long)((EXTI->IMR >> 12) & 1UL),
               (unsigned long)((EXTI->PR >> 12) & 1UL));
    }
}

/* ===== WEDGE-RECOVER: LC 楔死后的硬复位自愈(deinit+init+全配置重写) =====
 * 目的:验证"芯片级楔死"假设——若硬复位后 TX/IRQ 引擎复活,即坐实。 */
static uint8_t lora_chip_hw_recover(LoraInstance *inst) {
    printf("[RECOVER] chip=%u hw reset start...\r\n", (unsigned)inst->chip);
    if (inst->chip == LORA_CHIP_LLCC68) {
        if (llcc68_deinit((llcc68_handle_t *)inst->context) != 0) {
            printf("[RECOVER] lc deinit fail\r\n");
            return 1;
        }
        if (llcc68_init((llcc68_handle_t *)inst->context) != 0) {
            printf("[RECOVER] lc init fail\r\n");
            return 1;
        }
    } else {
        if (sx1262_deinit((sx1262_handle_t *)inst->context) != 0) {
            printf("[RECOVER] sx deinit fail\r\n");
            return 1;
        }
        if (sx1262_init((sx1262_handle_t *)inst->context) != 0) {
            printf("[RECOVER] sx init fail\r\n");
            return 1;
        }
    }
    if (lora_radio_config(inst) != 0) {
        printf("[RECOVER] radio config fail\r\n");
        return 1;
    }
    inst->irq_status = 0;
    if (inst->chip == LORA_CHIP_LLCC68) {
        ulTaskNotifyValueClear((TaskHandle_t)Llcc68IrqTaskHandle, 0xFFFFFFFF);
    } else {
        ulTaskNotifyValueClear((TaskHandle_t)Sx1262IrqTaskHandle, 0xFFFFFFFF);
    }
    printf("[RECOVER] chip=%u hw reset done\r\n", (unsigned)inst->chip);
    return 0;
}

/* 在芯片业务任务中被调用:只做业务、只做决策,两芯片通用(参数化)。
 * 纯分层:IRQ 任务只负责"读并通知",这里按 irq_status 决定下一步动作。
 * 分发规则:任一模式 running 时全部交给状态机 lora_rt_step(状态机内部
 * 自行发起 CAD/RX 命令);停表(IDLE)长听时按事件位决定重挂接收 or 停 STANDBY。
 * TX 由本芯片 LoraChipTask 的 lora_tx_step 处理,不在本函数内做发送。 */
void lora_chip_process(LoraInstance *inst) {
    if (inst == NULL) {
        return;
    }
    /* 运行阶段分流:SCAN/MONITOR/GUARD/TX 任一 running 时,所有来自 IRQ 的
     * 通知统一交给状态机 lora_rt_step,由它按 phase 推进一步
     * (TX 也在状态机里,不再由任务直接跑循环)。 */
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

/* 发一包 TX 数据(业务任务上下文,SPI 只在这里做)。
 * 负载/参数已由 lora_host_tx_start 写进 runtime,这里只负责写 FIFO + SET_TX。 */
static void lora_tx_send_one(LoraInstance *inst) {
    ap_lora_runtime_t *rt = inst->rt;
    if (rt == NULL || rt->tx_payload_len == 0) {
        return;
    }
    inst->pkt.payload_len = rt->tx_payload_len;       /* 显式包头长度 = 实际负载 */
    if (lora_send(inst, rt->tx_payload, rt->tx_payload_len) != 0) {
        printf("TX FAIL (tx=%u)\r\n", (unsigned)rt->tx_total);
    }
    rt->tx_total++;
    if ((rt->tx_total % 20) == 0) {
        printf("TX total=%u\r\n", (unsigned)rt->tx_total);
    }
}

/* TX 单步处理(由 lora_chip_process -> lora_rt_step 调度,一次唤醒一步):
 *   radio=IDLE : 发一包,记下发送时刻,radio=TX
 *   radio=TX   : TX_DONE -> radio=IDLE(等下一个 interval 再发)
 *                超过 interval+500ms 仍无 TX_DONE -> 停止 TX 并上报上位机
 * 不使用 while/不阻塞任务,节奏由 LoraChipTask 的 ulTaskNotifyTake 超时控制。
 * 超时不做硬复位:停任务 + AP_PACKET_TX_STOP_RSP(result=1, err_code=6, kind=1)。 */
static void lora_tx_step(LoraInstance *inst) {
    ap_lora_runtime_t *rt = inst->rt;
    if (rt == NULL || !rt->running || rt->phase != LORA_PHASE_TX) {
        return;
    }

    if (rt->radio == LORA_RADIO_TX) {
        if (inst->irq_status & LORA_IRQ_TX_DONE) {
            inst->irq_status = 0;
            rt->radio = LORA_RADIO_IDLE;      /* 本包完成,等 interval 后发下一包 */
            return;
        }
        /* 未到超时窗口:可能是 IRQ 毛刺/残留通知,忽略 */
        if ((HAL_GetTick() - rt->tx_sent_ms) < (uint32_t)(rt->tx_interval_ms + 500)) {
            return;
        }
        /* 真超时:停止 TX,把异常结果返回上位机(不硬复位) */
        printf("TX timeout -> stop TX (tx=%u irq=0x%04X)\r\n",
               (unsigned)rt->tx_total, (unsigned)inst->irq_status);
        lora_host_preempt_current(inst);      /* running=0 / phase=IDLE / STANDBY */
        {
            lora_ap_tx_stat_t st;
            lora_host_fill_tx_stat(inst, 1, &st);   /* kind=1:异常结束 */
            st.result   = 1;                        /* 1=失败 */
            st.err_code = 6;                        /* 6=TX 超时 */
            st.tick_ms  = HAL_GetTick();
            EthTcpSendPacket(AP_PACKET_TX_STOP_RSP, (const uint8_t *)&st, sizeof(st));
        }
        inst->irq_status = 0;
        return;
    }

    /* radio=IDLE:发下一包 */
    inst->irq_status = 0;                     /* 清掉上一轮残留事件 */
    lora_tx_send_one(inst);
    rt->tx_sent_ms = HAL_GetTick();
    rt->radio = LORA_RADIO_TX;
}