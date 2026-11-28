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

    //runtime内容初始化
    s_llcc68_inst.rt           = &s_llcc68_rt;
    s_llcc68_rt.inst           = &s_llcc68_inst;
    s_llcc68_rt.phase          = LORA_PHASE_IDLE;
    s_llcc68_rt.running        = 0;
    s_llcc68_rt.scan_table     = g_lora_llcc68_scan_table;
    s_llcc68_rt.scan_result    = s_llcc68_result;
    s_llcc68_rt.table_len      = g_lora_llcc68_scan_table_len;
    s_llcc68_rt.table_idx      = 0;

    /* 4) 切接收通路并进入连续接收(内部会 apply_config 并拉 LC68_RX) */
    if (lora_start_rx(&s_llcc68_inst) != 0) {
        return 5;
    }

    /* 5) 初始化完成,开放 IRQ 任务处理。
     * 此前 SX1262/LLCC68 的 DIO1 处于复位/上电毛刺阶段,IRQ 任务对未初始化
     * 句柄执行 apply_config 会刷一堆 APPLY FAIL(return 2/3),这里后置开关。
     * 开门前顺便清空 IRQ 任务在初始化期间累计的毛刺通知计数,
     * 否则开门瞬间残留通知会立即被消费,多跑一次假的收包流程。 */
    ulTaskNotifyValueClear((TaskHandle_t)Sx1262IrqTaskHandle, 0xFFFFFFFF);
    ulTaskNotifyValueClear((TaskHandle_t)Llcc68IrqTaskHandle, 0xFFFFFFFF);
    s_sx1262_inst.ready = 1;
    s_llcc68_inst.ready = 1;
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
 * 通知规则:只有"真正收到数据(rx_len > 0)"才通知本芯片业务任务。
 *   RX 芯片(LLCC68)的 RX_DONE -> 唤醒 Llcc68ChipTask 去做业务;
 *   TX 芯片(SX1262)的 TX_DONE -> 没有数据,不唤醒 LoraTest,
 *   这样发送完成的 DIO1 不会干扰 LoraTest 的丢包统计节奏。
 * 跨芯片的握手通知("LLCC68 收包 -> 通知 SX1262")已挪到业务层。 */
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

    /* 按本次中断触发的事件位分派动作,而不是无条件 start_rx。
     * 这样 SX1262 的 TX_DONE 不再被强行切成连续 RX,CRC_ERR 不误唤醒业务,
     * CAD 事件也保留下来供扫描状态机消费。 */
    if (inst->irq_status & LORA_IRQ_RX_DONE) {
        /* 真收包:重挂接听 + 唤醒本芯片业务任务 */
        lora_start_rx(inst);
        if (inst->task != NULL) {
            xTaskNotifyGive(inst->task);
        }
    } else if (inst->irq_status & (LORA_IRQ_CRC_ERR | LORA_IRQ_TIMEOUT)) {
        /* 坏包/超时:只重挂继续听,业务任务零打扰 */
        lora_start_rx(inst);
    } else if (inst->irq_status & LORA_IRQ_TX_DONE) {
        /* 发送完成:停在 STANDBY,等下一次 lora_send 全量配置,不再被切成 RX */
    } else if (inst->irq_status & (LORA_IRQ_CAD_DONE | LORA_IRQ_CAD_DETECTED)) {
        /* CAD 事件:接 CAD 扫描状态机(入口先占位,后续方案A填充) */
    } else {
        /* 未知事件,兜底重挂接听 */
        lora_start_rx(inst);
    }
}

/* 在芯片业务任务中被调用:只做业务,两芯片通用(参数化)。
 * 业务暂未实现,先打印 IRQ 任务交过来的数据;后续解析/上报/扫描都加在这里。
 * 跨芯片握手在这里做:LLCC68(RX)收到合法包 -> 通知 SX1262(TX)业务任务,
 * 用于 LoraTest 的丢包统计/发送节奏(原 IRQ 层 lora_rx_receive 里的硬编码通知)。 */
void lora_chip_process(LoraInstance *inst) {
    if (inst == NULL) {
        return;
    }
    if (inst->rx_valid) {
        g_rx_ok++;
        printf("RX OK len=%u data=%.*s\r\n", (unsigned)inst->rx_len,
               LORA_PAYLOAD_LEN, (const char *)inst->rx_active_buf);
        /* 业务层握手:LLCC68(RX)收到合法包 -> 通知 SX1262(TX)业务任务 */
        if (inst == lora_get_llcc68()) {
            LoraInstance *tx = lora_get_sx1262();
            if (tx->task != NULL) {
                xTaskNotifyGive(tx->task);
            }
        }
    } else {
        printf("RX bad len=%u\r\n", (unsigned)inst->rx_len);
    }
}

/* 业务任务主循环:发一包 -> 等 IRQ 任务的二次通知 -> 统计。
 * 注意:两颗芯片已经在 LoraInit() 里初始化完毕,这里不再做任何初始化。 */
void LoraTest(void) {
    uint8_t msg[] = LORA_PAYLOAD;
    const uint8_t msg_len = sizeof(msg) - 1;

    /* 业务任务把自己登记为 SX1262 的专属任务(接收侧由芯片任务通知它) */
    s_sx1262_inst.task = xTaskGetCurrentTaskHandle();

    printf("\r\nLoRa LibDriver IRQ-driven loop start\r\n");

    for (;;) {
        /* 1) 发送前把包头长度设成实际负载长度
         *    (lora_send 内部用 inst->pkt.payload_len 写显式包头) */
        s_sx1262_inst.pkt.payload_len = msg_len;
        /* 清掉上一轮可能残留的通知,保证这次等的是本包 */
        ulTaskNotifyTake(pdTRUE, 0);
        if (lora_send(&s_sx1262_inst, msg, msg_len) != 0) {
            printf("TX FAIL (tx=%u)\r\n", (unsigned)g_tx_total);
        }
        g_tx_total++;

        /* 2) 等业务层的握手通知:LLCC68 收到合法包后,由 lora_chip_process()
         *    在业务层通知本任务;收到 = 这包收发闭环,超时 = 丢包。
         *    接收结果的打印在 lora_chip_process() 里,这里只负责节奏和丢包统计。 */
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(500)) == 0) {
            printf("RX MISS (tx=%u ok=%u)\r\n", (unsigned)g_tx_total, (unsigned)g_rx_ok);
        }

        /* 3) 统计输出 */
        if ((g_tx_total % 10) == 0) {
            printf("STAT tx=%u rxok=%u exti=%u (%u%%)\r\n", (unsigned)g_tx_total,
                   (unsigned)g_rx_ok, (unsigned)g_exti_cnt,
                   (unsigned)(100UL * g_rx_ok / g_tx_total));
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}