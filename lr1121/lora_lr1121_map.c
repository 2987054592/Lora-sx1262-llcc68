//
// LR1121 参数映射(硬件相关,与 MCU0/原理图对齐)
//

#include "lora_lr1121_map.h"

/* PA 内部参数(实现细节,不对外暴露) */
#define LR1121_PA_DUTY_CYCLE   0x04
#define LR1121_PA_HP_SEL       0x07
#define LR1121_PA_LP_SEL       0x00

/* SKY13588-460LF 真值表:
 *   V1/V2 = 00 -> shutdown
 *           10 -> RFC 到 J2(接收通路,MCU0 实测可用)
 *           01 -> RFC 到 J1(发射通路)
 *           11 -> RFC 到 J3(备用/2.4G)
 * 其中 V1 = RFSW0 = LR1121 DIO5,V2 = RFSW1 = LR1121 DIO6,
 * 由 lr11xx_system_set_dio_as_rf_switch() 下发表,芯片自动翻转。 */
static const lr11xx_system_rfswitch_cfg_t s_lr1121_rf_switch = {
    .enable  = LR11XX_SYSTEM_RFSW0_HIGH | LR11XX_SYSTEM_RFSW1_HIGH,
    .standby = 0,
    .rx      = LR11XX_SYSTEM_RFSW0_HIGH,   /* J2 */
    .tx      = LR11XX_SYSTEM_RFSW1_HIGH,   /* J1 */
    .tx_hp   = LR11XX_SYSTEM_RFSW1_HIGH,
    .tx_hf   = 0,                          /* 2.4G 不用 */
    .gnss    = 0,
    .wifi    = 0,
};

uint8_t lora_lr1121_sync8(uint16_t sync_word)
{
    if (sync_word == 0)
    {
        return (uint8_t)LORA_LR1121_SYNC_WORD;
    }
    return (uint8_t)(sync_word >> 8);
}

uint8_t lora_lr1121_cad_symb(lora_cad_sym_t sym)
{
    static const uint8_t map[] = {0x01, 0x02, 0x04, 0x08, 0x10};

    if ((uint8_t)sym >= (uint8_t)sizeof(map))
    {
        return 0x08;                       /* 越界退回 8 符号(默认扫描值) */
    }
    return map[(uint8_t)sym];
}

uint16_t lora_lr1121_irq_bits(lr11xx_system_irq_mask_t irq)
{
    uint16_t bits = 0;

    if (irq & LR11XX_SYSTEM_IRQ_TX_DONE)                { bits |= LORA_IRQ_TX_DONE; }
    if (irq & LR11XX_SYSTEM_IRQ_RX_DONE)                { bits |= LORA_IRQ_RX_DONE; }
    if (irq & LR11XX_SYSTEM_IRQ_PREAMBLE_DETECTED)      { bits |= LORA_IRQ_PREAMBLE_DETECTED; }
    if (irq & LR11XX_SYSTEM_IRQ_SYNC_WORD_HEADER_VALID) { bits |= LORA_IRQ_SYNC_WORD_VALID; }
    if (irq & LR11XX_SYSTEM_IRQ_HEADER_ERROR)           { bits |= LORA_IRQ_HEADER_ERR; }
    if (irq & LR11XX_SYSTEM_IRQ_CRC_ERROR)              { bits |= LORA_IRQ_CRC_ERR; }
    if (irq & LR11XX_SYSTEM_IRQ_CAD_DONE)               { bits |= LORA_IRQ_CAD_DONE; }
    if (irq & LR11XX_SYSTEM_IRQ_CAD_DETECTED)           { bits |= LORA_IRQ_CAD_DETECTED; }
    if (irq & LR11XX_SYSTEM_IRQ_TIMEOUT)                { bits |= LORA_IRQ_TIMEOUT; }
    return bits;
}

const lr11xx_system_rfswitch_cfg_t *lora_lr1121_rfswitch_cfg(void)
{
    return &s_lr1121_rf_switch;
}

void lora_lr1121_pa_cfg(const LoraInstance *inst, lr11xx_radio_pa_cfg_t *pa)
{
    int8_t dbm = inst->rf.tx_dbm;

    if (dbm > LORA_LR1121_TX_DBM_MAX)
    {
        dbm = LORA_LR1121_TX_DBM_MAX;
    }
    if (dbm >= LORA_LR1121_PA_HP_DBM_MIN)
    {
        pa->pa_sel        = LR11XX_RADIO_PA_SEL_HP;
        pa->pa_reg_supply = LR11XX_RADIO_PA_REG_SUPPLY_VBAT;
        pa->pa_duty_cycle = LR1121_PA_DUTY_CYCLE;
        pa->pa_hp_sel     = LR1121_PA_HP_SEL;
    }
    else
    {
        pa->pa_sel        = LR11XX_RADIO_PA_SEL_LP;
        pa->pa_reg_supply = LR11XX_RADIO_PA_REG_SUPPLY_VREG;
        pa->pa_duty_cycle = LR1121_PA_DUTY_CYCLE;
        pa->pa_hp_sel     = LR1121_PA_LP_SEL;
    }
}
