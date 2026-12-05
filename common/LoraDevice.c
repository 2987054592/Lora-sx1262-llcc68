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

/* ============================ LR1121 适配层(原样保留) ============================
 * LR1121 用 Semtech 官方 lr11xx 驱动,与 LibDriver 的 SX1262/LLCC68 差异:
 *   1) 没有 handle/LINK 宏:所有 API 都是 context + 全局静态实例;
 *   2) IRQ 不是回调:必须主动 get_and_clear_irq_status,再按需读 FIFO;
 *   3) 同步字是 8bit,写入前取高字节。 */
#define LR1121_CALIB_MASK   0x3F

static uint8_t lora_lr1121_bind(LoraInstance *inst)
{
    if (inst->hw.spi == NULL || inst->hw.cs.Gpio == NULL ||
        inst->hw.reset.Gpio == NULL || inst->hw.busy.Gpio == NULL)
    {
        return 1;
    }
    const lr11xx_system_rfswitch_cfg_t *rf_sw = lora_lr1121_rfswitch_cfg();

    if (lr11xx_system_reset(&inst->ctx) != LR11XX_STATUS_OK)                                  { return 1; }
    if (lr11xx_system_set_reg_mode(&inst->ctx, LR11XX_SYSTEM_REG_MODE_LDO) != LR11XX_STATUS_OK) { return 1; }
    if (lr11xx_system_set_dio_as_rf_switch(&inst->ctx, rf_sw) != LR11XX_STATUS_OK)            { return 1; }
    if (lr11xx_system_set_tcxo_mode(&inst->ctx, LR11XX_SYSTEM_TCXO_CTRL_1_8V,
                                    LORA_LR1121_TCXO_TICKS) != LR11XX_STATUS_OK)         { return 1; }
    if (lr11xx_system_cfg_lfclk(&inst->ctx, LR11XX_SYSTEM_LFCLK_XTAL, true) != LR11XX_STATUS_OK) { return 1; }
    if (lr11xx_system_clear_errors(&inst->ctx) != LR11XX_STATUS_OK)                           { return 1; }
    if (lr11xx_system_calibrate(&inst->ctx, LR1121_CALIB_MASK) != LR11XX_STATUS_OK)           { return 1; }
    if (lr11xx_system_clear_irq_status(&inst->ctx, LR11XX_SYSTEM_IRQ_ALL_MASK) != LR11XX_STATUS_OK) { return 1; }

    inst->ctx.drv = NULL;      /* LR1121(Semtech)驱动无库状态:drv 恒为 NULL,ctx 本身即其所需全部 */
    return 0;
}

/* 三颗 SX1262 共用一份 LibDriver 驱动,但 interface 必须各自独立
 * (LibDriver 的 interface 回调不带 handle,只能靠静态实例区分芯片)。 */
#define LORA_SX1262_LINK_ALL(h)                                    \
    DRIVER_SX1262_LINK_INIT((h), sx1262_handle_t);                      \
    DRIVER_SX1262_LINK_SPI_INIT((h), sx1262_interface_spi_init);                   \
    DRIVER_SX1262_LINK_SPI_DEINIT((h), sx1262_interface_spi_deinit);               \
    DRIVER_SX1262_LINK_SPI_WRITE_READ((h), sx1262_interface_spi_write_read);       \
    DRIVER_SX1262_LINK_RESET_GPIO_INIT((h), sx1262_interface_reset_gpio_init);     \
    DRIVER_SX1262_LINK_RESET_GPIO_DEINIT((h), sx1262_interface_reset_gpio_deinit); \
    DRIVER_SX1262_LINK_RESET_GPIO_WRITE((h), sx1262_interface_reset_gpio_write);   \
    DRIVER_SX1262_LINK_BUSY_GPIO_INIT((h), sx1262_interface_busy_gpio_init);       \
    DRIVER_SX1262_LINK_BUSY_GPIO_DEINIT((h), sx1262_interface_busy_gpio_deinit);   \
    DRIVER_SX1262_LINK_BUSY_GPIO_READ((h), sx1262_interface_busy_gpio_read);       \
    DRIVER_SX1262_LINK_DELAY_MS((h), sx1262_interface_delay_ms);                   \
    DRIVER_SX1262_LINK_DEBUG_PRINT((h), sx1262_interface_debug_print)

/* LLCC68 LINK 宏(当前单实例,PFX = llcc68_interface;将来多颗时套用 SX1262 的多槽模式) */
#define LORA_LLCC68_LINK_ALL(h)                                    \
    DRIVER_LLCC68_LINK_INIT((h), llcc68_handle_t);                      \
    DRIVER_LLCC68_LINK_SPI_INIT((h), llcc68_interface_spi_init);                   \
    DRIVER_LLCC68_LINK_SPI_DEINIT((h), llcc68_interface_spi_deinit);               \
    DRIVER_LLCC68_LINK_SPI_WRITE_READ((h), llcc68_interface_spi_write_read);       \
    DRIVER_LLCC68_LINK_RESET_GPIO_INIT((h), llcc68_interface_reset_gpio_init);     \
    DRIVER_LLCC68_LINK_RESET_GPIO_DEINIT((h), llcc68_interface_reset_gpio_deinit); \
    DRIVER_LLCC68_LINK_RESET_GPIO_WRITE((h), llcc68_interface_reset_gpio_write);   \
    DRIVER_LLCC68_LINK_BUSY_GPIO_INIT((h), llcc68_interface_busy_gpio_init);       \
    DRIVER_LLCC68_LINK_BUSY_GPIO_DEINIT((h), llcc68_interface_busy_gpio_deinit);   \
    DRIVER_LLCC68_LINK_BUSY_GPIO_READ((h), llcc68_interface_busy_gpio_read);       \
    DRIVER_LLCC68_LINK_DELAY_MS((h), llcc68_interface_delay_ms);                   \
    DRIVER_LLCC68_LINK_DEBUG_PRINT((h), llcc68_interface_debug_print)

/* SX1262 时钟源:板上模块用 DIO3 供电的 32MHz TCXO */
#define LORA_SX1262_TCXO_VOLTAGE   SX1262_TCXO_VOLTAGE_1P8V
#define LORA_SX1262_TCXO_DELAY     640

/* ============================ 公共 helper(非多态) ============================ */

/* 厂商规格长复位(50ms 低 / 20ms 高),SX1262 与 LLCC68 的 bind 共用。
 * 复位脚一律走 inst->hw.reset(LoraManager 在 bind 前已填好)。 */
static void lora_hw_reset_long(LoraInstance *inst)
{
    if (inst->hw.reset.Gpio == NULL) {
        return;
    }
    HAL_GPIO_WritePin(inst->hw.reset.Gpio, inst->hw.reset.pin, GPIO_PIN_RESET);
    HAL_Delay(50);
    HAL_GPIO_WritePin(inst->hw.reset.Gpio, inst->hw.reset.pin, GPIO_PIN_SET);
    HAL_Delay(20);
}

/* 天线开关:SW1=RX 通路,SW2=TX 通路。按 inst->id 查引脚对,
 * 不再用 SX_RX/LC68_RX 等全局宏。
 * 当前实例:SX1262_0/1/2 = id 1/2/3;LLCC68 只有一颗,any id 走 LC68 引脚。 */
static void lora_sx_set_ant(LoraInstance *inst, int is_tx)
{
    GPIO_TypeDef *sw1_port = NULL, *sw2_port = NULL;
    uint16_t sw1_pin = 0, sw2_pin = 0;

    if (inst->chip == LORA_CHIP_LLCC68) {
        /* LLCC68 单实例:直接复用 LC68_RX/TX 引脚对 */
        sw1_port = LC68_RX_GPIO_Port; sw1_pin = LC68_RX_Pin;
        sw2_port = LC68_TX_GPIO_Port; sw2_pin = LC68_TX_Pin;
    } else {
        switch (inst->id) {
            case 2:  /* SX1262_1 */
                sw1_port = SX1_SW1_GPIO_Port; sw1_pin = SX1_SW1_Pin;
                sw2_port = SX1_SW2_GPIO_Port; sw2_pin = SX1_SW2_Pin;
                break;
            case 3:  /* SX1262_2 */
                sw1_port = SX2_SW1_GPIO_Port; sw1_pin = SX2_SW1_Pin;
                sw2_port = SX2_SW2_GPIO_Port; sw2_pin = SX2_SW2_Pin;
                break;
            default: /* SX1262_0 */
                sw1_port = SX_RX_GPIO_Port;  sw1_pin = SX_RX_Pin;
                sw2_port = SX_TX_GPIO_Port;  sw2_pin = SX_TX_Pin;
                break;
        }
    }
    if (sw1_port == NULL || sw2_port == NULL) {
        return;
    }
    if (is_tx) {
        HAL_GPIO_WritePin(sw2_port, sw2_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(sw1_port, sw1_pin, GPIO_PIN_RESET);
    } else {
        HAL_GPIO_WritePin(sw1_port, sw1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(sw2_port, sw2_pin, GPIO_PIN_RESET);
    }
}

/* =====================================================================
 *                      SX1262 实现(原 switch case 原样搬入)
 * ===================================================================== */
static uint8_t sx1262_bind_impl(LoraInstance *inst, void *handle)
{
    lora_hw_reset_long(inst);
    sx1262_handle_t *h = (sx1262_handle_t *)handle;

    LORA_SX1262_LINK_ALL(h);
    DRIVER_SX1262_LINK_RECEIVE_CALLBACK(h, sx1262_interface_receive_callback);
    inst->ctx.drv = h;
    return (sx1262_init(&inst->ctx) != 0) ? 2 : 0;
}

static uint8_t sx1262_radio_config_impl(LoraInstance *inst)
{
    lora_if_ctx_t *ctx = &inst->ctx;

    uint8_t tcxo_rc = sx1262_set_dio3_as_tcxo_ctrl(ctx, LORA_SX1262_TCXO_VOLTAGE,
                                                   LORA_SX1262_TCXO_DELAY);
    (void)tcxo_rc;
    sx1262_set_standby(ctx, SX1262_CLOCK_SOURCE_XTAL_32MHZ);
    sx1262_set_stop_timer_on_preamble(ctx, SX1262_BOOL_FALSE);
    sx1262_set_regulator_mode(ctx, SX1262_REGULATOR_MODE_DC_DC_LDO);
    sx1262_set_pa_config(ctx, 0x04, 0x07);
    sx1262_set_rx_tx_fallback_mode(ctx, SX1262_RX_TX_FALLBACK_MODE_STDBY_XOSC);
    sx1262_clear_irq_status(ctx, LORA_IRQ_ALL);
    sx1262_set_dio_irq_params(ctx, LORA_IRQ_DIO1, LORA_IRQ_DIO1,
                              LORA_IRQ_NONE, LORA_IRQ_NONE);
    if (sx1262_set_packet_type(ctx, SX1262_PACKET_TYPE_LORA) != 0) {
        return 1;
    }
    sx1262_set_buffer_base_address(ctx, 0x00, 0x00);
    sx1262_set_lora_symb_num_timeout(ctx, 0);
    sx1262_set_ocp(ctx, 0x38);
    return 0;
}

static uint8_t sx1262_apply_config_impl(LoraInstance *inst)
{
    lora_if_ctx_t *ctx = &inst->ctx;
    uint32_t frf_reg;

    CK(sx1262_set_lora_modulation_params(ctx, inst->mod.sf, inst->mod.bw, inst->mod.cr, inst->mod.ldro));
    CK(sx1262_set_lora_packet_params(ctx,
        inst->pkt.preamble_len,
        (sx1262_lora_header_t)inst->pkt.header,
        inst->pkt.payload_len,
        (sx1262_lora_crc_type_t)inst->pkt.crc,
        (sx1262_bool_t)inst->pkt.iq));
    CK(sx1262_set_cad_params(ctx,
        (sx1262_lora_cad_symbol_num_t)inst->cad.symbol_num,
        inst->cad.det_peak,
        inst->cad.det_min,
        (sx1262_lora_cad_exit_mode_t)inst->cad.exit_mode,
        inst->cad.timeout));
    CK(sx1262_set_tx_params(ctx, inst->rf.tx_dbm, SX1262_RAMP_TIME_3400US));
    CK(sx1262_frequency_convert_to_register(ctx, inst->rf.freq_hz, &frf_reg));
    CK(sx1262_set_rf_frequency(ctx, frf_reg));
    CK(sx1262_set_lora_sync_word(ctx, inst->rf.sync_word));
    CK(sx1262_set_rx_gain(ctx, inst->rf.rx_gain));
    return 0;
}

static uint8_t sx1262_start_cad_impl(LoraInstance *inst)
{
    lora_if_ctx_t *ctx = &inst->ctx;
    sx1262_handle_t *h = (sx1262_handle_t *)ctx->drv;
    lora_sx_set_ant(inst, 0);
    sx1262_clear_irq_status(ctx, LORA_IRQ_ALL);
    h->cad_done = 0;
    h->cad_detected = 0;
    return (sx1262_set_cad(ctx) != 0) ? 1 : 0;
}

static uint8_t sx1262_start_rx_impl(LoraInstance *inst)
{
    lora_if_ctx_t *ctx = &inst->ctx;
    sx1262_handle_t *h = (sx1262_handle_t *)ctx->drv;
    lora_sx_set_ant(inst, 0);
    h->timeout = 0;
    h->crc_error = 0;
    return (sx1262_continuous_receive(ctx) != 0) ? 1 : 0;
}

static uint8_t sx1262_send_impl(LoraInstance *inst, const uint8_t *buf, uint16_t len)
{
    lora_if_ctx_t *ctx = &inst->ctx;
    sx1262_handle_t *h = (sx1262_handle_t *)ctx->drv;
    lora_sx_set_ant(inst, 1);
    h->tx_done = 0;
    if (sx1262_write_buffer(ctx, 0, (uint8_t *)buf, len) != 0) {
        return 1;
    }
    return (sx1262_set_tx(ctx, 0) != 0) ? 1 : 0;
}

static uint8_t sx1262_irq_handler_impl(LoraInstance *inst)
{
    return (sx1262_irq_handler(&inst->ctx) != 0) ? 1 : 0;
}

static uint8_t sx1262_set_idle_impl(LoraInstance *inst)
{
    return (sx1262_set_standby(&inst->ctx,
                               SX1262_CLOCK_SOURCE_XTAL_32MHZ) == 0) ? 0 : 1;
}

static int16_t sx1262_get_rssi_impl(LoraInstance *inst)
{
    uint8_t rssi_raw, signal_raw;
    int8_t  snr_raw;
    float   rssi, snr, signal;

    if (sx1262_get_lora_packet_status(&inst->ctx,
                                      &rssi_raw, &snr_raw, &signal_raw,
                                      &rssi, &snr, &signal) != 0) {
        return INT16_MIN;
    }
    return (int16_t)rssi;
}

static int8_t sx1262_get_snr_impl(LoraInstance *inst)
{
    uint8_t rssi_raw, signal_raw;
    int8_t  snr_raw;
    float   rssi, snr, signal;

    if (sx1262_get_lora_packet_status(&inst->ctx,
                                      &rssi_raw, &snr_raw, &signal_raw,
                                      &rssi, &snr, &signal) != 0) {
        return INT8_MIN;
    }
    return (int8_t)snr;
}

/* =====================================================================
 *                      LLCC68 实现(原 switch case 原样搬入)
 * ===================================================================== */
static uint8_t llcc68_bind_impl(LoraInstance *inst, void *handle)
{
    lora_hw_reset_long(inst);
    llcc68_handle_t *h = (llcc68_handle_t *)handle;

    /* LLCC68 有且只有一颗:单套符号,直接复用 */
    LORA_LLCC68_LINK_ALL(h);
    DRIVER_LLCC68_LINK_RECEIVE_CALLBACK(h, llcc68_interface_receive_callback);
    inst->ctx.drv = h;
    return (llcc68_init(&inst->ctx) != 0) ? 2 : 0;
}

static uint8_t llcc68_radio_config_impl(LoraInstance *inst)
{
    lora_if_ctx_t *ctx = &inst->ctx;

    llcc68_set_standby(ctx, LLCC68_CLOCK_SOURCE_XTAL_32MHZ);
    llcc68_set_stop_timer_on_preamble(ctx, LLCC68_BOOL_FALSE);
    llcc68_set_regulator_mode(ctx, LLCC68_REGULATOR_MODE_DC_DC_LDO);
    llcc68_set_pa_config(ctx, 0x04, 0x07);
    llcc68_set_rx_tx_fallback_mode(ctx, LLCC68_RX_TX_FALLBACK_MODE_STDBY_XOSC);
    llcc68_clear_irq_status(ctx, LORA_IRQ_ALL);
    llcc68_set_dio_irq_params(ctx, LORA_IRQ_DIO1, LORA_IRQ_DIO1,
                              LORA_IRQ_NONE, LORA_IRQ_NONE);
    if (llcc68_set_packet_type(ctx, LLCC68_PACKET_TYPE_LORA) != 0) {
        return 1;
    }
    llcc68_set_buffer_base_address(ctx, 0x00, 0x00);
    llcc68_set_lora_symb_num_timeout(ctx, 0);
    llcc68_set_ocp(ctx, 0x38);
    return 0;
}

static uint8_t llcc68_apply_config_impl(LoraInstance *inst)
{
    lora_if_ctx_t *ctx = &inst->ctx;
    uint32_t frf_regs;

    CK(llcc68_set_lora_modulation_params(ctx, inst->mod.sf, inst->mod.bw, inst->mod.cr, inst->mod.ldro));
    CK(llcc68_set_lora_packet_params(ctx,
        inst->pkt.preamble_len,
        (llcc68_lora_header_t)inst->pkt.header,
        inst->pkt.payload_len,
        (llcc68_lora_crc_type_t)inst->pkt.crc,
        (llcc68_bool_t)inst->pkt.iq));
    CK(llcc68_set_cad_params(ctx,
        (llcc68_lora_cad_symbol_num_t)inst->cad.symbol_num,
        inst->cad.det_peak,
        inst->cad.det_min,
        (llcc68_lora_cad_exit_mode_t)inst->cad.exit_mode,
        inst->cad.timeout));
    CK(llcc68_set_tx_params(ctx, inst->rf.tx_dbm, LLCC68_RAMP_TIME_3400US));
    CK(llcc68_frequency_convert_to_register(ctx, inst->rf.freq_hz, &frf_regs));
    CK(llcc68_set_rf_frequency(ctx, frf_regs));
    CK(llcc68_set_lora_sync_word(ctx, inst->rf.sync_word));
    CK(llcc68_set_rx_gain(ctx, inst->rf.rx_gain));
    return 0;
}

static uint8_t llcc68_start_cad_impl(LoraInstance *inst)
{
    lora_if_ctx_t *ctx = &inst->ctx;
    llcc68_handle_t *hs = (llcc68_handle_t *)ctx->drv;
    lora_sx_set_ant(inst, 0);                 /* 选 RX 通路 */
    llcc68_clear_irq_status(ctx, LORA_IRQ_ALL);
    hs->cad_done = 0;
    hs->cad_detected = 0;
    return (llcc68_set_cad(ctx) != 0) ? 1 : 0;
}

static uint8_t llcc68_start_rx_impl(LoraInstance *inst)
{
    lora_if_ctx_t *ctx = &inst->ctx;
    llcc68_handle_t *hs = (llcc68_handle_t *)ctx->drv;
    lora_sx_set_ant(inst, 0);                 /* 选 RX 通路 */
    hs->timeout = 0;
    hs->crc_error = 0;
    return (llcc68_continuous_receive(ctx) != 0) ? 1 : 0;
}

static uint8_t llcc68_send_impl(LoraInstance *inst, const uint8_t *buf, uint16_t len)
{
    lora_if_ctx_t *ctx = &inst->ctx;
    llcc68_handle_t *hs = (llcc68_handle_t *)ctx->drv;
    lora_sx_set_ant(inst, 1);                 /* 选 TX 通路 */
    hs->tx_done = 0;
    if (llcc68_write_buffer(ctx, 0, (uint8_t *)buf, len) != 0) {
        return 1;
    }
    return (llcc68_set_tx(ctx, 0) != 0) ? 1 : 0;
}

static uint8_t llcc68_irq_handler_impl(LoraInstance *inst)
{
    return (llcc68_irq_handler(&inst->ctx) != 0) ? 1 : 0;
}

static uint8_t llcc68_set_idle_impl(LoraInstance *inst)
{
    return (llcc68_set_standby(&inst->ctx,
                               LLCC68_CLOCK_SOURCE_XTAL_32MHZ) == 0) ? 0 : 1;
}

static int16_t llcc68_get_rssi_impl(LoraInstance *inst)
{
    uint8_t rssi_raw, signal_raw;
    int8_t  snr_raw;
    float   rssi, snr, signal;

    if (llcc68_get_lora_packet_status(&inst->ctx,
                                      &rssi_raw, &snr_raw, &signal_raw,
                                      &rssi, &snr, &signal) != 0) {
        return INT16_MIN;
    }
    return (int16_t)rssi;
}

static int8_t llcc68_get_snr_impl(LoraInstance *inst)
{
    uint8_t rssi_raw, signal_raw;
    int8_t  snr_raw;
    float   rssi, snr, signal;

    if (llcc68_get_lora_packet_status(&inst->ctx,
                                      &rssi_raw, &snr_raw, &signal_raw,
                                      &rssi, &snr, &signal) != 0) {
        return INT8_MIN;
    }
    return (int8_t)snr;
}

/* =====================================================================
 *                      LR1121 实现(原 switch case 原样搬入)
 * ===================================================================== */
static uint8_t lr1121_bind_impl(LoraInstance *inst, void *handle)
{
    (void)handle;
    return lora_lr1121_bind(inst);
}

static uint8_t lr1121_radio_config_impl(LoraInstance *inst)
{
    if (lr11xx_system_set_standby(&inst->ctx, LR11XX_SYSTEM_STANDBY_CFG_XOSC) != LR11XX_STATUS_OK) {
        return 1;
    }
    if (lr11xx_radio_set_pkt_type(&inst->ctx, LR11XX_RADIO_PKT_TYPE_LORA) != LR11XX_STATUS_OK) {
        return 1;
    }
    lr11xx_radio_set_rx_tx_fallback_mode(&inst->ctx, LR11XX_RADIO_FALLBACK_STDBY_XOSC);
    lr11xx_radio_cfg_rx_boosted(&inst->ctx, true);
    lr11xx_system_set_dio_irq_params(&inst->ctx, LORA_LR1121_DIO1_MASK, 0);
    lr11xx_system_clear_irq_status(&inst->ctx, LR11XX_SYSTEM_IRQ_ALL_MASK);
    return (lr11xx_radio_set_lora_sync_word(&inst->ctx,
                lora_lr1121_sync8(inst->rf.sync_word)) == LR11XX_STATUS_OK) ? 0 : 1;
}

static uint8_t lr1121_apply_config_impl(LoraInstance *inst)
{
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

    lora_lr1121_pa_cfg(inst, &pa);
    CK(lr11xx_radio_set_pa_cfg(&inst->ctx, &pa));
    CK(lr11xx_radio_set_tx_params(&inst->ctx, dbm, LR11XX_RADIO_RAMP_48_US));
    CK(lr11xx_radio_set_lora_mod_params(&inst->ctx, &mod));
    CK(lr11xx_radio_set_lora_pkt_params(&inst->ctx, &pkt));
    CK(lr11xx_radio_set_cad_params(&inst->ctx, &cad));
    CK(lr11xx_radio_set_rf_freq(&inst->ctx, inst->rf.freq_hz));
    CK(lr11xx_radio_set_lora_sync_word(&inst->ctx, lora_lr1121_sync8(inst->rf.sync_word)));
    return 0;
}

static uint8_t lr1121_start_cad_impl(LoraInstance *inst)
{
    /* 天线开关由芯片 DIO5/DIO6 自动驱动,这里只发 CAD */
    if (lr11xx_system_clear_irq_status(&inst->ctx, LR11XX_SYSTEM_IRQ_ALL_MASK) != LR11XX_STATUS_OK) {
        return 1;
    }
    return (lr11xx_radio_set_cad(&inst->ctx) != LR11XX_STATUS_OK) ? 1 : 0;
}

static uint8_t lr1121_start_rx_impl(LoraInstance *inst)
{
    /* 连续接收:LR11xx 用 RTC step,0xFFFFFF 表示永不超时 */
    return (lr11xx_radio_set_rx_with_timeout_in_rtc_step(&inst->ctx,
                LORA_LR1121_RX_CONTINUOUS) != LR11XX_STATUS_OK) ? 1 : 0;
}

static uint8_t lr1121_send_impl(LoraInstance *inst, const uint8_t *buf, uint16_t len)
{
    uint16_t n = len;
    if (n > LORA_LR1121_PAYLOAD_MAX) {
        n = LORA_LR1121_PAYLOAD_MAX;
    }
    if (lr11xx_regmem_write_buffer8(&inst->ctx, (const uint8_t *)buf, (uint8_t)n) != LR11XX_STATUS_OK) {
        return 1;
    }
    return (lr11xx_radio_set_tx(&inst->ctx, 0) != LR11XX_STATUS_OK) ? 1 : 0;
}

static uint8_t lr1121_irq_handler_impl(LoraInstance *inst)
{
    ap_lora_runtime_t *rt = inst->rt;
    lr11xx_system_irq_mask_t irq = 0;

    if (rt == NULL) {
        return 1;   /* LR11xx 无驱动回调,结果必须落在 runtime */
    }
    if (lr11xx_system_get_and_clear_irq_status(&inst->ctx, &irq) != LR11XX_STATUS_OK) {
        return 1;
    }
    irq &= LORA_LR1121_DIO1_MASK;
    rt->irq_status |= lora_lr1121_irq_bits(irq);

    if (irq & LR11XX_SYSTEM_IRQ_RX_DONE) {
        lr11xx_radio_rx_buffer_status_t bs;

        if (lr11xx_radio_get_rx_buffer_status(&inst->ctx, &bs) == LR11XX_STATUS_OK &&
            bs.pld_len_in_bytes > 0) {
            uint16_t n = bs.pld_len_in_bytes;
            if (n > (uint16_t)sizeof(rt->rx_active_buf)) {
                n = (uint16_t)sizeof(rt->rx_active_buf);
            }
            if (lr11xx_regmem_read_buffer8(&inst->ctx, rt->rx_active_buf,
                                           bs.buffer_start_pointer,
                                           (uint8_t)n) == LR11XX_STATUS_OK) {
                rt->rx_len   = n;
                rt->rx_valid = 1;
            }
        }
    }
    return 0;
}

static uint8_t lr1121_set_idle_impl(LoraInstance *inst)
{
    return (lr11xx_system_set_standby(&inst->ctx,
               LR11XX_SYSTEM_STANDBY_CFG_XOSC) == LR11XX_STATUS_OK) ? 0 : 1;
}

static int16_t lr1121_get_rssi_impl(LoraInstance *inst)
{
    lr11xx_radio_pkt_status_lora_t st;
    if (lr11xx_radio_get_lora_pkt_status(&inst->ctx, &st) != LR11XX_STATUS_OK) {
        return INT16_MIN;
    }
    return (int16_t)st.rssi_pkt_in_dbm;
}

static int8_t lr1121_get_snr_impl(LoraInstance *inst)
{
    lr11xx_radio_pkt_status_lora_t st;
    if (lr11xx_radio_get_lora_pkt_status(&inst->ctx, &st) != LR11XX_STATUS_OK) {
        return INT8_MIN;
    }
    return (int8_t)st.snr_pkt_in_db;
}

/* =====================================================================
 *                      三张 const ops 表
 * ===================================================================== */
static const lora_ops_t g_sx1262_ops = {
    .bind         = sx1262_bind_impl,
    .radio_config = sx1262_radio_config_impl,
    .apply_config = sx1262_apply_config_impl,
    .start_cad    = sx1262_start_cad_impl,
    .start_rx     = sx1262_start_rx_impl,
    .send         = sx1262_send_impl,
    .irq_handler  = sx1262_irq_handler_impl,
    .set_idle     = sx1262_set_idle_impl,
    .get_rssi     = sx1262_get_rssi_impl,
    .get_snr      = sx1262_get_snr_impl,
};

static const lora_ops_t g_llcc68_ops = {
    .bind         = llcc68_bind_impl,
    .radio_config = llcc68_radio_config_impl,
    .apply_config = llcc68_apply_config_impl,
    .start_cad    = llcc68_start_cad_impl,
    .start_rx     = llcc68_start_rx_impl,
    .send         = llcc68_send_impl,
    .irq_handler  = llcc68_irq_handler_impl,
    .set_idle     = llcc68_set_idle_impl,
    .get_rssi     = llcc68_get_rssi_impl,
    .get_snr      = llcc68_get_snr_impl,
};

static const lora_ops_t g_lr1121_ops = {
    .bind         = lr1121_bind_impl,
    .radio_config = lr1121_radio_config_impl,
    .apply_config = lr1121_apply_config_impl,
    .start_cad    = lr1121_start_cad_impl,
    .start_rx     = lr1121_start_rx_impl,
    .send         = lr1121_send_impl,
    .irq_handler  = lr1121_irq_handler_impl,
    .set_idle     = lr1121_set_idle_impl,
    .get_rssi     = lr1121_get_rssi_impl,
    .get_snr      = lr1121_get_snr_impl,
};

/* 全工程唯一一处按芯片分发:初始化时填表一次,之后公共层只认 inst->ops */
void lora_bind_ops(LoraInstance *inst)
{
    if (inst == NULL) {
        return;
    }
    switch (inst->chip) {
        case LORA_CHIP_SX1262: inst->ops = &g_sx1262_ops; break;
        case LORA_CHIP_LLCC68: inst->ops = &g_llcc68_ops; break;
        case LORA_CHIP_LR1121: inst->ops = &g_lr1121_ops; break;
        default:               inst->ops = NULL; break;
    }
}

/* =====================================================================
 *                对外 API:签名不变,内部走函数表
 * ===================================================================== */

uint8_t lora_driver_bind(LoraInstance *inst, void *handle)
{
    if (inst == NULL || inst->ops == NULL || inst->ops->bind == NULL) {
        return 1;
    }
    return inst->ops->bind(inst, handle);
}

uint8_t lora_radio_config(LoraInstance *inst)
{
    if (inst == NULL || inst->ops == NULL || inst->ops->radio_config == NULL) {
        return 1;
    }
    return inst->ops->radio_config(inst);
}

uint8_t lora_apply_config(LoraInstance *inst)
{
    if (inst == NULL || inst->ops == NULL || inst->ops->apply_config == NULL) {
        return 1;
    }
    return inst->ops->apply_config(inst);
}

/* 把扫描表一项灌入实例(无芯片差异,不进 ops 表) */
void lora_load_scan_item(LoraInstance *inst, const lora_scan_item_t *item)
{
    inst->mod.sf = item->sf;
    inst->mod.bw = item->bw;
    inst->mod.cr = item->cr;
    inst->mod.ldro = item->ldro;
    inst->pkt.header = item->header;
    inst->pkt.crc = item->crc;
    inst->pkt.iq = item->iq;
    inst->pkt.payload_len = item->payload_len;
    inst->cad.symbol_num = item->cad_sym;
    inst->rf.freq_hz = item->freq_hz;
}

/* 公共前置(IQ 强制非翻转 + STANDBY + 全参数写入)对所有芯片一致,
 * 留在 wrapper;impl 只做芯片特有的"发 CAD"动作。 */
uint8_t lora_start_cad(LoraInstance *inst)
{
    lora_iq_t iq_saved;
    if (inst == NULL || inst->ops == NULL || inst->ops->start_cad == NULL) {
        return 1;
    }
    iq_saved = inst->pkt.iq;
    inst->pkt.iq = LORA_IQ_NORMAL;
    if (lora_set_idle(inst) != 0) {
        inst->pkt.iq = iq_saved;
        return 1;
    }
    if (lora_apply_config(inst) != 0) {
        inst->pkt.iq = iq_saved;
        return 1;
    }
    inst->pkt.iq = iq_saved;
    return inst->ops->start_cad(inst);
}

uint8_t lora_start_rx(LoraInstance *inst)
{
    if (inst == NULL || inst->ops == NULL || inst->ops->start_rx == NULL) {
        return 1;
    }
    if (lora_apply_config(inst) != 0) {
        return 1;
    }
    return inst->ops->start_rx(inst);
}

uint8_t lora_send(LoraInstance *inst, const uint8_t *buf, uint16_t len)
{
    if (inst == NULL || inst->ops == NULL || inst->ops->send == NULL) {
        return 1;
    }
    if (lora_apply_config(inst) != 0) {
        return 1;
    }
    return inst->ops->send(inst, buf, len);
}

uint8_t lora_irq_handler(LoraInstance *inst)
{
    if (inst == NULL || inst->ops == NULL || inst->ops->irq_handler == NULL) {
        return 1;
    }
    return inst->ops->irq_handler(inst);
}

uint8_t lora_set_idle(LoraInstance *inst)
{
    if (inst == NULL || inst->ops == NULL || inst->ops->set_idle == NULL) {
        return 1;
    }
    return inst->ops->set_idle(inst);
}

int16_t lora_get_rssi(LoraInstance *inst)
{
    if (inst == NULL || inst->ops == NULL || inst->ops->get_rssi == NULL) {
        return INT16_MIN;
    }
    return inst->ops->get_rssi(inst);
}

int8_t lora_get_snr(LoraInstance *inst)
{
    if (inst == NULL || inst->ops == NULL || inst->ops->get_snr == NULL) {
        return INT8_MIN;
    }
    return inst->ops->get_snr(inst);
}
