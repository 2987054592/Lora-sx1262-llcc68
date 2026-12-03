//
// Created by 114514 on 2026/11/18.
//

#include "LoraDevice.h"

#include <stdio.h>

/* 调试期用:apply_config 里任何一步失败都会打印,静默失败是排查大敌 */
#define CK(x) do { uint8_t _r = (x); if (_r != 0) printf("APPLY FAIL: %s -> %d\r\n", #x, _r); } while (0)

#include "driver_llcc68.h"
#include "driver_llcc68_interface.h"
#include "driver_sx1262.h"
#include "driver_sx1262_interface.h"
#include "lr11xx_radio.h"
#include "lr11xx_system.h"
#include "lr11xx_regmem.h"
#include "driver_lr1121_interface.h"
#include "lora_lr1121_map.h"

/* ============================ LR1121 适配层 ============================
 * LR1121 用 Semtech 官方 lr11xx 驱动,与 LibDriver 的 SX1262/LLCC68 差异:
 *   1) 没有 handle/LINK 宏:所有 API 都是 context + 全局静态实例,引脚/SPI
 *      由 lr1121 interface 从 inst->hw 读取,因此这里统一传 NULL 作为 context;
 *   2) IRQ 不是回调:必须主动 get_and_clear_irq_status,再按需读 FIFO;
 *   3) 同步字是 8bit,而实例里保存的是 16bit(LibDriver 风格),写入前取高字节。
 * 参数映射/开关表/PA 选择等硬件相关逻辑在 lr1121/lora_lr1121_map.c;
 * 常量(SYNC_WORD / RX_CONTINUOUS / TCXO_TICKS / DIO1_MASK)在 LoraStruct.h。 */

/* 校准块:全部校准(与 MCU0 一致) */
#define LR1121_CALIB_MASK   0x3F

/* LR1121 绑定 + 系统级初始化(复位后的固定序列,对齐 MCU0) */
static uint8_t lora_lr1121_bind(LoraInstance *inst)
{
    /* 硬件描述必须由上层(LoraManager)填好,interface 直接按 inst->hw 操作 */
    if (inst->hw.spi == NULL || inst->hw.cs.Gpio == NULL ||
        inst->hw.reset.Gpio == NULL || inst->hw.busy.Gpio == NULL)
    {
        return 1;
    }

    /* 射频开关表(硬件相关)定义在 lr1121/lora_lr1121_map.c */
    const lr11xx_system_rfswitch_cfg_t *rf_sw = lora_lr1121_rfswitch_cfg();

    lr1121_interface_set_instance(inst);

    if (lr11xx_system_reset(NULL) != LR11XX_STATUS_OK)                                  { return 1; }
    if (lr11xx_system_set_reg_mode(NULL, LR11XX_SYSTEM_REG_MODE_LDO) != LR11XX_STATUS_OK) { return 1; }
    if (lr11xx_system_set_dio_as_rf_switch(NULL, rf_sw) != LR11XX_STATUS_OK)            { return 1; }
    if (lr11xx_system_set_tcxo_mode(NULL, LR11XX_SYSTEM_TCXO_CTRL_1_8V,
                                    LORA_LR1121_TCXO_TICKS) != LR11XX_STATUS_OK)         { return 1; }
    if (lr11xx_system_cfg_lfclk(NULL, LR11XX_SYSTEM_LFCLK_XTAL, true) != LR11XX_STATUS_OK) { return 1; }
    if (lr11xx_system_clear_errors(NULL) != LR11XX_STATUS_OK)                           { return 1; }
    if (lr11xx_system_calibrate(NULL, LR1121_CALIB_MASK) != LR11XX_STATUS_OK)           { return 1; }
    if (lr11xx_system_clear_irq_status(NULL, LR11XX_SYSTEM_IRQ_ALL_MASK) != LR11XX_STATUS_OK) { return 1; }

    inst->context = NULL;      /* LR11xx 无句柄,interface 用静态实例 */
    inst->rx_buf  = NULL;      /* 接收数据由本文件直接写入 rx_active_buf */
    return 0;
}


/* 三颗 SX1262 共用一份 LibDriver 驱动,但 interface 必须各自独立
 * (LibDriver 的 interface 回调不带 handle,只能靠静态实例区分芯片)。
 * PFX = sx1262_interface / sx1262_1_interface / sx1262_2_interface。 */
#define LORA_SX1262_LINK_ALL(h, PFX)                                    \
    DRIVER_SX1262_LINK_INIT((h), sx1262_handle_t);                      \
    DRIVER_SX1262_LINK_SPI_INIT((h), PFX##_spi_init);                   \
    DRIVER_SX1262_LINK_SPI_DEINIT((h), PFX##_spi_deinit);               \
    DRIVER_SX1262_LINK_SPI_WRITE_READ((h), PFX##_spi_write_read);       \
    DRIVER_SX1262_LINK_RESET_GPIO_INIT((h), PFX##_reset_gpio_init);     \
    DRIVER_SX1262_LINK_RESET_GPIO_DEINIT((h), PFX##_reset_gpio_deinit); \
    DRIVER_SX1262_LINK_RESET_GPIO_WRITE((h), PFX##_reset_gpio_write);   \
    DRIVER_SX1262_LINK_BUSY_GPIO_INIT((h), PFX##_busy_gpio_init);       \
    DRIVER_SX1262_LINK_BUSY_GPIO_DEINIT((h), PFX##_busy_gpio_deinit);   \
    DRIVER_SX1262_LINK_BUSY_GPIO_READ((h), PFX##_busy_gpio_read);       \
    DRIVER_SX1262_LINK_DELAY_MS((h), PFX##_delay_ms);                   \
    DRIVER_SX1262_LINK_DEBUG_PRINT((h), PFX##_debug_print)

uint8_t lora_driver_bind(LoraInstance *inst, void *handle) {
    /* LR1121 走官方 lr11xx 驱动,没有 LibDriver 的 handle/LINK 宏,单独一条路径 */
    if (inst->chip == LORA_CHIP_LR1121) {
        (void)handle;
        return lora_lr1121_bind(inst);
    }
    /* 先做厂商规格的长复位(50ms 低 / 20ms 高),避免芯片停在 BUSY 卡死态。
     * 复位脚统一走 inst->hw.reset(由 LoraManager 在 bind 前填充);
     * 若未填充(防御)退回按 chip 选宏。 */
    GPIO_TypeDef *rst_port = inst->hw.reset.Gpio;
    uint16_t      rst_pin  = inst->hw.reset.pin;
    if (rst_port == NULL) {
        rst_port = (inst->chip == LORA_CHIP_SX1262) ? SX_REST_GPIO_Port : LC68_REST_GPIO_Port;
        rst_pin  = (inst->chip == LORA_CHIP_SX1262) ? SX_REST_Pin        : LC68_REST_Pin;
    }
    HAL_GPIO_WritePin(rst_port, rst_pin, GPIO_PIN_RESET);
    HAL_Delay(50);
    HAL_GPIO_WritePin(rst_port, rst_pin, GPIO_PIN_SET);
    HAL_Delay(20);
    switch (inst->chip) {
        case LORA_CHIP_SX1262: {
            sx1262_handle_t *h = (sx1262_handle_t *)handle;

            /* interface 内部按 inst->id 归档到对应槽位(各自静态实例/互斥锁) */
            sx1262_interface_set_instance(inst);
            if (inst->id == 2) {
                LORA_SX1262_LINK_ALL(h, sx1262_1_interface);
            } else if (inst->id == 3) {
                LORA_SX1262_LINK_ALL(h, sx1262_2_interface);
            } else {
                LORA_SX1262_LINK_ALL(h, sx1262_interface);
            }
            DRIVER_SX1262_LINK_RECEIVE_CALLBACK(h,inst->callBack);
            inst->context = h;
            inst->rx_buf = h->receive_buf;
            if (sx1262_init(h) != 0) {
                return 2;   /* init 失败（如回调未挂 / SPI 链路不通） */
            }
            return 0;
        }
        case LORA_CHIP_LLCC68: {
            llcc68_handle_t *h = (llcc68_handle_t *)handle;
            llcc68_interface_set_instance(inst);
            DRIVER_LLCC68_LINK_INIT(h, llcc68_handle_t);
            DRIVER_LLCC68_LINK_SPI_INIT(h, llcc68_interface_spi_init);
            DRIVER_LLCC68_LINK_SPI_DEINIT(h, llcc68_interface_spi_deinit);
            DRIVER_LLCC68_LINK_SPI_WRITE_READ(h, llcc68_interface_spi_write_read);
            DRIVER_LLCC68_LINK_RESET_GPIO_INIT(h, llcc68_interface_reset_gpio_init);
            DRIVER_LLCC68_LINK_RESET_GPIO_DEINIT(h, llcc68_interface_reset_gpio_deinit);
            DRIVER_LLCC68_LINK_RESET_GPIO_WRITE(h, llcc68_interface_reset_gpio_write);
            DRIVER_LLCC68_LINK_BUSY_GPIO_INIT(h, llcc68_interface_busy_gpio_init);
            DRIVER_LLCC68_LINK_BUSY_GPIO_DEINIT(h, llcc68_interface_busy_gpio_deinit);
            DRIVER_LLCC68_LINK_BUSY_GPIO_READ(h, llcc68_interface_busy_gpio_read);
            DRIVER_LLCC68_LINK_DELAY_MS(h, llcc68_interface_delay_ms);
            DRIVER_LLCC68_LINK_DEBUG_PRINT(h, llcc68_interface_debug_print);
            DRIVER_LLCC68_LINK_RECEIVE_CALLBACK(h,inst->callBack);
            inst->context = h;
            inst->rx_buf = h->receive_buf;
            if (llcc68_init(h) != 0) {
                return 2;   /* init 失败 */
            }
            return 0;
        }
        default:
            return 1;
    }
    return 0;
}

/* SX1262 时钟源:板上模块用 DIO3 供电的 32MHz TCXO(NT2016SA,原理图 PAGE06)。
 * 不使能 DIO3 的话芯片停在内部 RC:SPI 读写正常,但 CAD/RX/TX 永远不产生
 * 事件(DIO1 不来),现象就是"命令都发成功、之后一片空白"。
 * 电压按 TCXO 额定值,先 1.8V;若仍不起振,依次试 3.0V / 3.3V。 */
#define LORA_SX1262_TCXO_VOLTAGE   SX1262_TCXO_VOLTAGE_1P8V
#define LORA_SX1262_TCXO_DELAY     640   /* 单位 15.625us:640 ≈ 10ms 起振等待 */

/* 一次性 LoRa 模式配置：init 只做复位自检，这里补齐运行前必须烧写的寄存器。
 * 关键：packet type 必须切 LoRa、DIO1 中断掩码必须打开，否则 cad_done / tx_done 永不置位。 */
uint8_t lora_radio_config(LoraInstance *inst) {
    switch (inst->chip) {
        case LORA_CHIP_SX1262: {
            sx1262_handle_t *h = (sx1262_handle_t *)inst->context;

            uint8_t tcxo_rc = sx1262_set_dio3_as_tcxo_ctrl(h, LORA_SX1262_TCXO_VOLTAGE,
                                                           LORA_SX1262_TCXO_DELAY);
            (void)tcxo_rc;                 /* 0=成功;失败时后面 CAD 会停在 STBY,便于现场判断 */
            sx1262_set_standby(h, SX1262_CLOCK_SOURCE_XTAL_32MHZ);
            sx1262_set_stop_timer_on_preamble(h, SX1262_BOOL_FALSE);
            sx1262_set_regulator_mode(h, SX1262_REGULATOR_MODE_DC_DC_LDO);  /* 与已验证配置一致:DC-DC + LDO */
            sx1262_set_pa_config(h, 0x04, 0x07);                          /* 支持到 +22dBm */
            sx1262_set_rx_tx_fallback_mode(h, SX1262_RX_TX_FALLBACK_MODE_STDBY_XOSC);
            sx1262_clear_irq_status(h, LORA_IRQ_ALL);
            /* DIO1 只映射终止类事件:避免在包传输过程中读 SPI(会被射频干扰) */
            sx1262_set_dio_irq_params(h, LORA_IRQ_DIO1, LORA_IRQ_DIO1,
                                      LORA_IRQ_NONE, LORA_IRQ_NONE);
            if (sx1262_set_packet_type(h, SX1262_PACKET_TYPE_LORA) != 0) {
                return 1;   /* 切 LoRa 模式失败 */
            }
            sx1262_set_buffer_base_address(h, 0x00, 0x00);
            sx1262_set_lora_symb_num_timeout(h, 0);
            sx1262_set_ocp(h, 0x38);                                      /* 140mA */
            return 0;
        }
        case LORA_CHIP_LLCC68: {
            llcc68_handle_t *h = (llcc68_handle_t *)inst->context;

            llcc68_set_standby(h, LLCC68_CLOCK_SOURCE_XTAL_32MHZ);
            llcc68_set_stop_timer_on_preamble(h, LLCC68_BOOL_FALSE);
            llcc68_set_regulator_mode(h, LLCC68_REGULATOR_MODE_DC_DC_LDO);
            llcc68_set_pa_config(h, 0x04, 0x07);                          /* 支持到 +22dBm */
            llcc68_set_rx_tx_fallback_mode(h, LLCC68_RX_TX_FALLBACK_MODE_STDBY_XOSC);
            llcc68_clear_irq_status(h, LORA_IRQ_ALL);
            /* 接收侧必须把终止类事件映射到 DIO1,否则中断模式收不到 */
            llcc68_set_dio_irq_params(h, LORA_IRQ_DIO1, LORA_IRQ_DIO1,
                                      LORA_IRQ_NONE, LORA_IRQ_NONE);
            if (llcc68_set_packet_type(h, LLCC68_PACKET_TYPE_LORA) != 0) {
                return 1;
            }
            llcc68_set_buffer_base_address(h, 0x00, 0x00);
            llcc68_set_lora_symb_num_timeout(h, 0);
            llcc68_set_ocp(h, 0x38);                                      /* 140mA */
            return 0;
        }
        case LORA_CHIP_LR1121: {
            /* 固定模式配置:LoRa 包型 / 回退模式 / RX boost / DIO1 事件 / 同步字。
             * 频率与调制参数在 lora_apply_config 里逐条写入。 */
            if (lr11xx_system_set_standby(NULL, LR11XX_SYSTEM_STANDBY_CFG_XOSC) != LR11XX_STATUS_OK) {
                return 1;
            }
            if (lr11xx_radio_set_pkt_type(NULL, LR11XX_RADIO_PKT_TYPE_LORA) != LR11XX_STATUS_OK) {
                return 1;
            }
            lr11xx_radio_set_rx_tx_fallback_mode(NULL, LR11XX_RADIO_FALLBACK_STDBY_XOSC);
            /* 接收增益:LR1121 只有 boost 开关,按 MCU0 固定开 boost */
            lr11xx_radio_cfg_rx_boosted(NULL, true);
            lr11xx_system_set_dio_irq_params(NULL, LORA_LR1121_DIO1_MASK, 0);
            lr11xx_system_clear_irq_status(NULL, LR11XX_SYSTEM_IRQ_ALL_MASK);
            return (lr11xx_radio_set_lora_sync_word(NULL,
                        lora_lr1121_sync8(inst->rf.sync_word)) == LR11XX_STATUS_OK) ? 0 : 1;
        }
        default:
            return 1;
    }
    return 0;
}

uint8_t lora_apply_config(LoraInstance *inst) {
    switch (inst->chip) {
        case LORA_CHIP_SX1262: {
            sx1262_handle_t *h = (sx1262_handle_t *)inst->context;
            uint32_t frf_reg;

            CK(sx1262_set_lora_modulation_params(h,inst->mod.sf,inst->mod.bw,inst->mod.cr,inst->mod.ldro));
            CK(sx1262_set_lora_packet_params(h,
                inst->pkt.preamble_len,
                (sx1262_lora_header_t)inst->pkt.header,
                inst->pkt.payload_len,
                (sx1262_lora_crc_type_t)inst->pkt.crc,
                (sx1262_bool_t)inst->pkt.iq));

            /* CAD 参数 */
            CK(sx1262_set_cad_params(h,
                (sx1262_lora_cad_symbol_num_t)inst->cad.symbol_num,
                inst->cad.det_peak,
                inst->cad.det_min,
                (sx1262_lora_cad_exit_mode_t)inst->cad.exit_mode,
                inst->cad.timeout));

            CK(sx1262_set_tx_params(h, inst->rf.tx_dbm, SX1262_RAMP_TIME_3400US));
            CK(sx1262_frequency_convert_to_register(h,inst->rf.freq_hz,&frf_reg));
            CK(sx1262_set_rf_frequency(h, frf_reg));
            CK(sx1262_set_lora_sync_word(h, inst->rf.sync_word));
            CK(sx1262_set_rx_gain(h, inst->rf.rx_gain));
            return 0;
        }
        case LORA_CHIP_LLCC68: {
            llcc68_handle_t *hs = (llcc68_handle_t *)inst->context;
            uint32_t frf_regs;

            CK(llcc68_set_lora_modulation_params(hs,inst->mod.sf,inst->mod.bw,inst->mod.cr,inst->mod.ldro));
            CK(llcc68_set_lora_packet_params(hs,
                inst->pkt.preamble_len,
                (llcc68_lora_header_t)inst->pkt.header,
                inst->pkt.payload_len,
                (llcc68_lora_crc_type_t)inst->pkt.crc,
                (llcc68_bool_t)inst->pkt.iq));

            /* CAD 参数 */
            CK(llcc68_set_cad_params(hs,
                (llcc68_lora_cad_symbol_num_t)inst->cad.symbol_num,
                inst->cad.det_peak,
                inst->cad.det_min,
                (llcc68_lora_cad_exit_mode_t)inst->cad.exit_mode,
                inst->cad.timeout));

            CK(llcc68_set_tx_params(hs, inst->rf.tx_dbm, LLCC68_RAMP_TIME_3400US));

            CK(llcc68_frequency_convert_to_register(hs,inst->rf.freq_hz,&frf_regs));
            CK(llcc68_set_rf_frequency(hs, frf_regs));
            CK(llcc68_set_lora_sync_word(hs, inst->rf.sync_word));
            CK(llcc68_set_rx_gain(hs, inst->rf.rx_gain));
            return 0;
        }
        case LORA_CHIP_LR1121: {
            lr11xx_radio_mod_params_lora_t mod;
            lr11xx_radio_pkt_params_lora_t pkt;
            lr11xx_radio_cad_params_t      cad;
            lr11xx_radio_pa_cfg_t          pa;
            int8_t dbm = inst->rf.tx_dbm;

            if (dbm > LORA_LR1121_TX_DBM_MAX) {
                dbm = LORA_LR1121_TX_DBM_MAX;
            }
            mod.sf   = (lr11xx_radio_lora_sf_t)inst->mod.sf;
            mod.bw   = (lr11xx_radio_lora_bw_t)inst->mod.bw;
            mod.cr   = (lr11xx_radio_lora_cr_t)inst->mod.cr;
            mod.ldro = (uint8_t)inst->mod.ldro;

            pkt.preamble_len_in_symb = inst->pkt.preamble_len;
            pkt.header_type          = (lr11xx_radio_lora_pkt_len_modes_t)inst->pkt.header;
            pkt.pld_len_in_bytes     = inst->pkt.payload_len;
            pkt.crc                  = (lr11xx_radio_lora_crc_t)inst->pkt.crc;
            pkt.iq                   = (lr11xx_radio_lora_iq_t)inst->pkt.iq;

            cad.cad_symb_nb     = lora_lr1121_cad_symb(inst->cad.symbol_num);
            cad.cad_detect_peak = inst->cad.det_peak;
            cad.cad_detect_min  = inst->cad.det_min;
            cad.cad_exit_mode   = (inst->cad.exit_mode == LORA_CAD_EXIT_RX)
                                  ? LR11XX_RADIO_CAD_EXIT_MODE_RX
                                  : LR11XX_RADIO_CAD_EXIT_MODE_STANDBYRC;
            cad.cad_timeout     = lr11xx_radio_convert_time_in_ms_to_rtc_step(inst->cad.timeout);

            /* PA 必须先于 set_tx_params(LR11xx 要求) */
            lora_lr1121_pa_cfg(inst, &pa);
            CK(lr11xx_radio_set_pa_cfg(NULL, &pa));
            CK(lr11xx_radio_set_tx_params(NULL, dbm, LR11XX_RADIO_RAMP_48_US));
            CK(lr11xx_radio_set_lora_mod_params(NULL, &mod));
            CK(lr11xx_radio_set_lora_pkt_params(NULL, &pkt));
            CK(lr11xx_radio_set_cad_params(NULL, &cad));
            CK(lr11xx_radio_set_rf_freq(NULL, inst->rf.freq_hz));
            CK(lr11xx_radio_set_lora_sync_word(NULL, lora_lr1121_sync8(inst->rf.sync_word)));
            return 0;
        }
    }
    return 1;
}
/* 把扫描表一项灌入实例（只改该动的字段，CAD 的 peak/min/exit 保持默认） */
void lora_load_scan_item(LoraInstance *inst, const lora_scan_item_t *item) {
    inst->mod.sf = item->sf;
    inst->mod.bw = item->bw;
    inst->mod.cr = item->cr;
    /* LDRO/HEADER 由扫描项携带(LDRO 在 lora_dyn_at 按 SF/BW 推导:符号时长>16ms 即 SF11/12 @ 125kHz) */
    inst->mod.ldro = item->ldro;
    inst->pkt.header = item->header;
    inst->pkt.crc = item->crc;
    inst->pkt.iq = item->iq;
    inst->pkt.payload_len = item->payload_len;
    inst->cad.symbol_num = item->cad_sym;
    inst->rf.freq_hz = item->freq_hz;
}
/* 按实例切 SX1262 天线开关:SW1=RX 通路,SW2=TX 通路。
 * SX_RX/SX_TX 宏只对应 SX1262_0,SX1/SX2 各有自己的引脚对。 */
static void lora_sx_set_ant(LoraInstance *inst, int is_tx) {
    GPIO_TypeDef *sw1_port, *sw2_port;
    uint16_t sw1_pin, sw2_pin;

    switch (inst->id) {
        case 2:
            sw1_port = SX1_SW1_GPIO_Port; sw1_pin = SX1_SW1_Pin;
            sw2_port = SX1_SW2_GPIO_Port; sw2_pin = SX1_SW2_Pin;
            break;
        case 3:
            sw1_port = SX2_SW1_GPIO_Port; sw1_pin = SX2_SW1_Pin;
            sw2_port = SX2_SW2_GPIO_Port; sw2_pin = SX2_SW2_Pin;
            break;
        default:
            sw1_port = SX_RX_GPIO_Port;   sw1_pin = SX_RX_Pin;
            sw2_port = SX_TX_GPIO_Port;   sw2_pin = SX_TX_Pin;
            break;
    }
    if (is_tx) {
        HAL_GPIO_WritePin(sw2_port, sw2_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(sw1_port, sw1_pin, GPIO_PIN_RESET);
    } else {
        HAL_GPIO_WritePin(sw1_port, sw1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(sw2_port, sw2_pin, GPIO_PIN_RESET);
    }
}

uint8_t lora_start_cad(LoraInstance *inst) {
    lora_iq_t iq_saved = inst->pkt.iq;            /* 保存原始 IQ，CAD 结束后恢复 */
    inst->pkt.iq = LORA_IQ_NORMAL;                /* CAD 只认非翻转信号，参考 lora_common.c L460-466 */
    /* 前置强制切 STANDBY:命中确认窗收完包后芯片可能仍在连续 RX,
     * 连续 RX 状态下 SET_CAD 会被芯片静默忽略(DIO1 永无事件,业务任务反复软超时卡死) */
    if (lora_set_idle(inst) != 0) {
        inst->pkt.iq = iq_saved;
        return 1;
    }
    if (lora_apply_config(inst) != 0) {
        inst->pkt.iq = iq_saved;                  /* 配置失败也恢复，不污染影子状态 */
        return 1;
    }
    inst->pkt.iq = iq_saved;                      /* IQ 已写入硬件，恢复 inst 供上层使用 */
    switch (inst->chip) {
        case LORA_CHIP_SX1262: {
            sx1262_handle_t *h = (sx1262_handle_t *)inst->context;
            lora_sx_set_ant(inst, 0);                 /* 选 RX 通路 */
            sx1262_clear_irq_status(h, LORA_IRQ_ALL);
            h->cad_done = 0;
            h->cad_detected = 0;
            if (sx1262_set_cad(h) != 0) {
                return 1;
            }
            break;
        }
        case LORA_CHIP_LLCC68: {
            llcc68_handle_t *hs = (llcc68_handle_t *)inst->context;
            HAL_GPIO_WritePin(LC68_RX_GPIO_Port, LC68_RX_Pin, GPIO_PIN_SET);
            HAL_GPIO_WritePin(LC68_TX_GPIO_Port, LC68_TX_Pin, GPIO_PIN_RESET);
            llcc68_clear_irq_status(hs, LORA_IRQ_ALL);
            hs->cad_done = 0;
            hs->cad_detected = 0;
            if (llcc68_set_cad(hs) != 0) {
                return 1;
            }
            break;
        }
        case LORA_CHIP_LR1121:
            /* 天线开关由芯片 DIO5/DIO6 自动驱动,这里只发 CAD */
            if (lr11xx_system_clear_irq_status(NULL, LR11XX_SYSTEM_IRQ_ALL_MASK) != LR11XX_STATUS_OK) {
                return 1;
            }
            if (lr11xx_radio_set_cad(NULL) != LR11XX_STATUS_OK) {
                return 1;
            }
            break;
        default:
            return 1;
    }
    return 0;
}

uint8_t lora_start_rx(LoraInstance *inst) {
    if (lora_apply_config(inst) != 0) {
        return 1;
    }
    switch (inst->chip) {
        case LORA_CHIP_SX1262: {
            sx1262_handle_t *h = (sx1262_handle_t *)inst->context;
            lora_sx_set_ant(inst, 0);
            h->timeout = 0;
            h->crc_error = 0;
            if (sx1262_continuous_receive(h) !=0) {
                return 1;
            }
            break;
        }
        case LORA_CHIP_LLCC68: {
            llcc68_handle_t *hs = (llcc68_handle_t *)inst->context;
            HAL_GPIO_WritePin(LC68_RX_GPIO_Port, LC68_RX_Pin, GPIO_PIN_SET);
            HAL_GPIO_WritePin(LC68_TX_GPIO_Port, LC68_TX_Pin, GPIO_PIN_RESET);
            hs->timeout = 0;
            hs->crc_error = 0;
            if (llcc68_continuous_receive(hs) !=0) {
                return 1;
            }
            break;
        }
        case LORA_CHIP_LR1121:
            /* 连续接收:LR11xx 用 RTC step,0xFFFFFF 表示永不超时 */
            if (lr11xx_radio_set_rx_with_timeout_in_rtc_step(NULL,
                    LORA_LR1121_RX_CONTINUOUS) != LR11XX_STATUS_OK) {
                return 1;
            }
            break;
        default:
            return 1;
    }
    return 0;
}

uint8_t lora_send(LoraInstance *inst, const uint8_t *buf, uint16_t len) {
    if (lora_apply_config(inst) != 0) {
        return 1;
    }
    switch (inst->chip) {
        case LORA_CHIP_SX1262: {
            sx1262_handle_t *h = (sx1262_handle_t *)inst->context;
            lora_sx_set_ant(inst, 1);
            h->tx_done = 0;
            if (sx1262_write_buffer(h, 0, (uint8_t *)buf, len) != 0) {
                return 1;
            }
            if (sx1262_set_tx(h, 0) != 0) {
                return 1;
            }
            break;
        }
        case LORA_CHIP_LLCC68: {
            llcc68_handle_t *hs = (llcc68_handle_t *)inst->context;
            HAL_GPIO_WritePin(LC68_TX_GPIO_Port, LC68_TX_Pin, GPIO_PIN_SET);
            HAL_GPIO_WritePin(LC68_RX_GPIO_Port, LC68_RX_Pin, GPIO_PIN_RESET);
            hs->tx_done = 0;
            if (llcc68_write_buffer(hs, 0, (uint8_t *)buf, len) != 0) {
                return 1;
            }
            if (llcc68_set_tx(hs, 0) != 0) {
                return 1;
            }
            break;
        }
        case LORA_CHIP_LR1121: {
            uint16_t n = len;

            if (n > LORA_LR1121_PAYLOAD_MAX) {
                n = LORA_LR1121_PAYLOAD_MAX;   /* LR11xx 单包长度上限 */
            }
            if (lr11xx_regmem_write_buffer8(NULL, (const uint8_t *)buf,
                                            (uint8_t)n) != LR11XX_STATUS_OK) {
                return 1;
            }
            if (lr11xx_radio_set_tx(NULL, 0) != LR11XX_STATUS_OK) {
                return 1;
            }
            break;
        }
        default:
            return 1;
    }
    return 0;
}

uint8_t lora_irq_handler(LoraInstance *inst) {
    switch (inst->chip) {
        case LORA_CHIP_SX1262: {
            sx1262_handle_t *h = (sx1262_handle_t *)inst->context;
            if (sx1262_irq_handler(h)!=0) {
                return 1;
            }
            break;
        }

        case LORA_CHIP_LLCC68: {
            llcc68_handle_t *hs = (llcc68_handle_t *)inst->context;
            if (llcc68_irq_handler(hs)!=0) {
                return 1;
            }
            break;
        }

        case LORA_CHIP_LR1121: {
            /* LR11xx 没有驱动回调:主动取 IRQ,若 RX_DONE 再读 FIFO。
             * get_and_clear 只清标志,FIFO 数据保留,读完再交给业务层。 */
            lr11xx_system_irq_mask_t irq = 0;

            if (lr11xx_system_get_and_clear_irq_status(NULL, &irq) != LR11XX_STATUS_OK) {
                return 1;
            }
            irq &= LORA_LR1121_DIO1_MASK;
            inst->irq_status |= lora_lr1121_irq_bits(irq);

            if (irq & LR11XX_SYSTEM_IRQ_RX_DONE) {
                lr11xx_radio_rx_buffer_status_t bs;

                if (lr11xx_radio_get_rx_buffer_status(NULL, &bs) == LR11XX_STATUS_OK &&
                    bs.pld_len_in_bytes > 0) {
                    uint16_t n = bs.pld_len_in_bytes;

                    if (n > (uint16_t)sizeof(inst->rx_active_buf)) {
                        n = (uint16_t)sizeof(inst->rx_active_buf);
                    }
                    if (lr11xx_regmem_read_buffer8(NULL, inst->rx_active_buf,
                                                   bs.buffer_start_pointer,
                                                   (uint8_t)n) == LR11XX_STATUS_OK) {
                        inst->rx_len   = n;
                        inst->rx_valid = 1;
                    }
                }
            }
            break;
        }

    }
    return 0;
}

uint8_t lora_set_idle(LoraInstance *inst) {
    switch (inst->chip) {
        case LORA_CHIP_SX1262:
            return (sx1262_set_standby((sx1262_handle_t *)inst->context,
                                       SX1262_CLOCK_SOURCE_XTAL_32MHZ) == 0) ? 0 : 1;
        case LORA_CHIP_LLCC68:
            return (llcc68_set_standby((llcc68_handle_t *)inst->context,
                                       LLCC68_CLOCK_SOURCE_XTAL_32MHZ) == 0) ? 0 : 1;
        case LORA_CHIP_LR1121:
            return (lr11xx_system_set_standby(NULL,
                       LR11XX_SYSTEM_STANDBY_CFG_XOSC) == LR11XX_STATUS_OK) ? 0 : 1;
        default:
            return 1;
    }
}

int16_t lora_get_rssi(LoraInstance *inst) {
    uint8_t rssi_raw, signal_raw;
    int8_t snr_raw;
    float rssi, snr, signal;

    switch (inst->chip) {
        case LORA_CHIP_SX1262:
            if (sx1262_get_lora_packet_status((sx1262_handle_t *)inst->context,
                                              &rssi_raw, &snr_raw, &signal_raw,
                                              &rssi, &snr, &signal) != 0) {
                return INT16_MIN;   /* 失败返回极值 */
            }
            return (int16_t)rssi;
        case LORA_CHIP_LLCC68:
            if (llcc68_get_lora_packet_status((llcc68_handle_t *)inst->context,
                                              &rssi_raw, &snr_raw, &signal_raw,
                                              &rssi, &snr, &signal) != 0) {
                return INT16_MIN;
            }
            return (int16_t)rssi;
        case LORA_CHIP_LR1121: {
            lr11xx_radio_pkt_status_lora_t st;

            if (lr11xx_radio_get_lora_pkt_status(NULL, &st) != LR11XX_STATUS_OK) {
                return INT16_MIN;
            }
            return (int16_t)st.rssi_pkt_in_dbm;
        }
        default:
            return INT16_MIN;
    }
}

int8_t lora_get_snr(LoraInstance *inst) {
    uint8_t rssi_raw, signal_raw;
    int8_t snr_raw;
    float rssi, snr, signal;

    switch (inst->chip) {
        case LORA_CHIP_SX1262:
            if (sx1262_get_lora_packet_status((sx1262_handle_t *)inst->context,
                                              &rssi_raw, &snr_raw, &signal_raw,
                                              &rssi, &snr, &signal) != 0) {
                return INT8_MIN;    /* 失败返回极值 */
            }
            return (int8_t)snr;
        case LORA_CHIP_LLCC68:
            if (llcc68_get_lora_packet_status((llcc68_handle_t *)inst->context,
                                              &rssi_raw, &snr_raw, &signal_raw,
                                              &rssi, &snr, &signal) != 0) {
                return INT8_MIN;
            }
            return (int8_t)snr;
        case LORA_CHIP_LR1121: {
            lr11xx_radio_pkt_status_lora_t st;

            if (lr11xx_radio_get_lora_pkt_status(NULL, &st) != LR11XX_STATUS_OK) {
                return INT8_MIN;
            }
            return (int8_t)st.snr_pkt_in_db;
        }
        default:
            return INT8_MIN;
    }
}