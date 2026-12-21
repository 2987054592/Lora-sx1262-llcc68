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
 * 任务分工(按任务类型划分,属性为类型级模板;句柄才按芯片实例区分):
 *   ISR            : 只 vTaskNotifyGiveFromISR,不做 SPI
 *   LoraRxTask     : 接收任务(ISR 只唤醒它;它做 SPI 取数据,再唤醒业务任务)
 *   LoraChipTask   : 芯片专属业务任务(类型模板,每颗芯片一个实例;SCAN/MONITOR/GUARD/RX 收包 + TX 发送)
 */

uint8_t LoraInit(void);                     // 初始化两颗芯片 + 配置 DIO1 + 进入连续接收,0=成功
LoraInstance *lora_get_sx1262(void);        // 取 SX1262 实例
LoraInstance *lora_get_llcc68(void);
LoraInstance *lora_get_sx1262_1(void);
LoraInstance *lora_get_sx1262_2(void);        // 取 LLCC68 实例
LoraInstance *lora_get_by_chip(uint8_t chip); // 芯片号(0=SX1262 1=LLCC68)->实例;未知返回 NULL
void lora_rx_receive(LoraInstance *inst);   // IRQ 任务里调用:STANDBY 下读包并重挂接收(参数化)
void lora_chip_process(LoraInstance *inst); // 芯片业务任务里调用:只做业务(参数化)
void lora_rt_scan_start(LoraInstance *inst);        // 启动一轮全表 CAD 盲扫:轮数取 dyn_cfg.exec_times
void lora_rt_monitor_start(LoraInstance *inst, const lora_scan_item_t *tgt, uint16_t rounds); // 重点监测:固定单点项跑有限轮数,到达后停止
void lora_rt_guard_start(LoraInstance *inst, const lora_scan_item_t *tgt, uint16_t rounds);   // 控守:固定单点项值守,rounds=0 无限轮,>0 有限轮跑完收尾

/* ---------- 上位机 TCP 命令入口(TcpDataProcess 分发调用;快照由调用方回 RSP) ---------- */
void lora_host_cad_cfg_start(LoraInstance *inst, const lora_ap_cad_cfg_req_t *req, lora_ap_stat_t *st); // CAD 参数配置:芯片级,该芯片后续所有 CAD 任务沿用
void lora_host_cad_start(LoraInstance *inst, const lora_ap_cad_req_t *req, uint16_t req_seq, lora_ap_stat_t *st);        // CAD 盲扫(SCAN 动态扫描),拒绝 exec_times=0(无限轮仅控守可);req_seq=发起命令请求序号,受理时绑定任务(结束时回带)
void lora_host_monitor_start(LoraInstance *inst, const lora_ap_mg_req_t *req, uint16_t req_seq, lora_ap_stat_t *st);     // 重点监测:完整参数单点循环,exec_times 必须 >0;req_seq=发起命令请求序号,受理时绑定任务(结束时回带)
void lora_host_guard_start(LoraInstance *inst, const lora_ap_mg_req_t *req, uint16_t req_seq, lora_ap_stat_t *st);       // 控守:完整参数单点循环,exec_times=0 允许无限轮,>0 有限轮;req_seq=发起命令请求序号,受理时绑定任务(结束时回带)
void lora_host_stop(LoraInstance *inst, lora_ap_stat_t *st);                                    // 停止当前任务,回当前统计快照
void lora_host_fill_stat(LoraInstance *inst, uint8_t kind, lora_ap_stat_t *st);                 // 快照回填(应答/状态查询/模式结束汇总共用)
void lora_host_tx_start(LoraInstance *inst, const lora_ap_tx_req_t *req, uint16_t req_seq, lora_ap_tx_stat_t *st); // 启动 TX:按上位机唯一指定参数+数据持续发(默认永久);req_seq=发起命令请求序号,受理时绑定任务(超时结束时回带)
void lora_host_tx_stop(LoraInstance *inst, lora_ap_tx_stat_t *st);                              // 停止 TX:停发包,回快照(含累计总包数)

#endif //LORACOPY_LORAMANAGER_H