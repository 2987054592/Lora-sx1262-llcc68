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

uint8_t lora_driver_bind(LoraInstance *inst, void *handle) {
    /* 硬件描述必须由上层(LoraManager)填好:interface 层直接按 inst->hw 操作,
     * 缺字段会在 SPI/GPIO 回调里空指针解引用,这里提前挡住。 */
    if (inst == NULL || inst->hw.spi == NULL || inst->hw.cs.Gpio == NULL ||
        inst->hw.reset.Gpio == NULL || inst->hw.busy.Gpio == NULL ||
        inst->hw.dio1.Gpio == NULL) {
        return 1;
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
            sx1262_interface_set_instance(inst);
            DRIVER_SX1262_LINK_INIT(h, sx1262_handle_t);
            DRIVER_SX1262_LINK_SPI_INIT(h, sx1262_interface_spi_init);
            DRIVER_SX1262_LINK_SPI_DEINIT(h, sx1262_interface_spi_deinit);
            DRIVER_SX1262_LINK_SPI_WRITE_READ(h, sx1262_interface_spi_write_read);
            DRIVER_SX1262_LINK_RESET_GPIO_INIT(h, sx1262_interface_reset_gpio_init);
            DRIVER_SX1262_LINK_RESET_GPIO_DEINIT(h, sx1262_interface_reset_gpio_deinit);
            DRIVER_SX1262_LINK_RESET_GPIO_WRITE(h, sx1262_interface_reset_gpio_write);
            DRIVER_SX1262_LINK_BUSY_GPIO_INIT(h, sx1262_interface_busy_gpio_init);
            DRIVER_SX1262_LINK_BUSY_GPIO_DEINIT(h, sx1262_interface_busy_gpio_deinit);
            DRIVER_SX1262_LINK_BUSY_GPIO_READ(h, sx1262_interface_busy_gpio_read);
            DRIVER_SX1262_LINK_DELAY_MS(h, sx1262_interface_delay_ms);
            DRIVER_SX1262_LINK_DEBUG_PRINT(h, sx1262_interface_debug_print);
            DRIVER_SX1262_LINK_RECEIVE_CALLBACK(h,inst->callBack);
            inst->context = h;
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

/* 一次性 LoRa 模式配置：init 只做复位自检，这里补齐运行前必须烧写的寄存器。
 * 关键：packet type 必须切 LoRa、DIO1 中断掩码必须打开，否则 cad_done / tx_done 永不置位。 */
uint8_t lora_radio_config(LoraInstance *inst) {
    switch (inst->chip) {
        case LORA_CHIP_SX1262: {
            sx1262_handle_t *h = (sx1262_handle_t *)inst->context;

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

/* 天线开关:按芯片类型选 RX/TX 引脚对(dev 两芯片各一组,不再散落在各动作里)。
 * SW1=RX 通路,SW2=TX 通路:发射拉高 TX、拉低 RX;接收反之。
 * 按 chip 而非 id 选择:id 是上位机逻辑号(1=SX/5=LC),与硬件连线无关。 */
static void lora_sx_set_ant(LoraInstance *inst, int is_tx) {
    GPIO_TypeDef *sw1_port, *sw2_port;
    uint16_t      sw1_pin, sw2_pin;

    if (inst->chip == LORA_CHIP_SX1262) {
        sw1_port = SX_RX_GPIO_Port;  sw1_pin = SX_RX_Pin;
        sw2_port = SX_TX_GPIO_Port;  sw2_pin = SX_TX_Pin;
    } else {
        sw1_port = LC68_RX_GPIO_Port;  sw1_pin = LC68_RX_Pin;
        sw2_port = LC68_TX_GPIO_Port;  sw2_pin = LC68_TX_Pin;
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
            lora_sx_set_ant(inst, 0);                 /* 选 RX 通路 */
            llcc68_clear_irq_status(hs, LORA_IRQ_ALL);
            hs->cad_done = 0;
            hs->cad_detected = 0;
            if (llcc68_set_cad(hs) != 0) {
                return 1;
            }
            break;
        }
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
            lora_sx_set_ant(inst, 0);                 /* 选 RX 通路 */
            h->timeout = 0;
            h->crc_error = 0;
            if (sx1262_continuous_receive(h) !=0) {
                return 1;
            }
            break;
        }
        case LORA_CHIP_LLCC68: {
            llcc68_handle_t *hs = (llcc68_handle_t *)inst->context;
            lora_sx_set_ant(inst, 0);                 /* 选 RX 通路 */
            hs->timeout = 0;
            hs->crc_error = 0;
            if (llcc68_continuous_receive(hs) !=0) {
                return 1;
            }
            break;
        }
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
            lora_sx_set_ant(inst, 1);                 /* 选 TX 通路 */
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
            lora_sx_set_ant(inst, 1);                 /* 选 TX 通路 */
            hs->tx_done = 0;
            if (llcc68_write_buffer(hs, 0, (uint8_t *)buf, len) != 0) {
                return 1;
            }
            if (llcc68_set_tx(hs, 0) != 0) {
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
    /* 结果缓冲挂在 runtime;未初始化时驱动回调会写空指针,提前挡住。 */
    if (inst == NULL || inst->rt == NULL) {
        return 1;
    }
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
        default:
            return INT8_MIN;
    }
}