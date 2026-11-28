//
// Created by 114514 on 2026/11/19.
//

#ifndef LORACOPY_LORAMANAGER_H
#define LORACOPY_LORAMANAGER_H
#include "main.h"
#include "LoraStruct.h"
#include "LoraDevice.h"

/* 双芯片管理:
 *   TX = SX1262 (SPI2)
 *   RX = LLCC68 (SPI3)
 * 两颗芯片使用一套 LibDriver 驱动;扫描参数由上位机下发/模拟下发动态生成。
 *
 * 任务分工(IRQ 任务只读数据,业务任务只做业务):
 *   ISR            : 只 vTaskNotifyGiveFromISR,不做 SPI
 *   Llcc68IrqTask  : LLCC68 读数据(STANDBY + 读 FIFO + 重挂)
 *   Sx1262IrqTask  : SX1262 读数据(与 LLCC68 对等,中断正式启用)
 *   Llcc68ChipTask : RX 芯片专属业务任务(inst->task),负责包处理 + 跨芯片握手
 *   LoraTestTask   : TX 业务任务,发送 + 丢包统计 */

uint8_t LoraInit(void);                     // 初始化两颗芯片 + 配置 DIO1 + 进入连续接收,0=成功
LoraInstance *lora_get_sx1262(void);        // 取 SX1262 实例
LoraInstance *lora_get_llcc68(void);        // 取 LLCC68 实例
void lora_rx_receive(LoraInstance *inst);   // IRQ 任务里调用:STANDBY 下读包并重挂接收(参数化)
void lora_chip_process(LoraInstance *inst); // 芯片业务任务里调用:只做业务(参数化)
void lora_rt_scan_start(LoraInstance *inst);        // 启动一轮全表 CAD 盲扫:轮数取 dyn_cfg.exec_times
void lora_rt_monitor_start(LoraInstance *inst, uint16_t lock_idx, uint16_t rounds); // 重点监测:锁定某项固定轮数,到达后停止
void lora_rt_guard_start(LoraInstance *inst, uint16_t lock_idx);                    // 控守:锁定某项长期值守(0=无限轮)
void LoraTest(void);                        // TX 业务任务:固定参数持续发包(本地测试信源)
void lora_sim_host_scan_start(void);        // 模拟上位机下发扫描参数并启动 CAD 盲扫(暂未接 TCP)

#endif //LORACOPY_LORAMANAGER_H