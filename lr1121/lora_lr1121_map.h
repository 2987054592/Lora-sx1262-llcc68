//
// LR1121 参数映射(硬件相关,与 MCU0/原理图对齐)
//

#ifndef LORA_LR1121_MAP_H
#define LORA_LR1121_MAP_H

#include "../../common/LoraStruct.h"
#include "lr11xx_radio_types.h"
#include "lr11xx_system_types.h"

/* 16bit(LibDriver 风格)同步字 -> 8bit(LR11xx):0x3444 -> 0x34,0x1424 -> 0x14 */
uint8_t lora_lr1121_sync8(uint16_t sync_word);

/* CAD 符号数:Copy 侧是索引 0..4,LR11xx 要的是 1/2/4/8/16 */
uint8_t lora_lr1121_cad_symb(lora_cad_sym_t sym);

/* LR11xx IRQ 位 -> 上层统一的 LORA_IRQ_* 位图 */
uint16_t lora_lr1121_irq_bits(lr11xx_system_irq_mask_t irq);

/* SKY13588-460LF 射频开关表(DIO5/DIO6 -> RFSW0/RFSW1 -> V1/V2) */
const lr11xx_system_rfswitch_cfg_t *lora_lr1121_rfswitch_cfg(void);

/* 按 inst->rf.tx_dbm 选 PA 档位(LP/VREG 或 HP/VBAT) */
void lora_lr1121_pa_cfg(const LoraInstance *inst, lr11xx_radio_pa_cfg_t *pa);

#endif /* LORA_LR1121_MAP_H */
