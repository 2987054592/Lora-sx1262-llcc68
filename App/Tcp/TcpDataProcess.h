//
// Created by 114514 on 2026/11/15.
//

#ifndef LORACOPY_TCPDATAPROCESS_H
#define LORACOPY_TCPDATAPROCESS_H
#include "main.h"
#include "../../common/LoraStruct.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "stream_buffer.h"
#include "cmsis_os.h"

/* StreamBuffer: 网口收到原始字节(接收 → 处理) */
#define TCP_RX_STREAM_SIZE  1024
/* Queue: 待发送的完整帧(处理 → 发送)。
 * 最长帧 = AP_HEADER(8) + ap_result(3) + lora_ap_hit_t(284) = 295B，元素取 320B 留余量。
 * 控守/扫描 CAD 命中可能连续突发，队列加深到 64 帧（约 20KB），避免队列满丢命中帧。 */
#define TCP_TX_ITEM_SIZE    320
#define TCP_TX_QUEUE_LEN    32
/* 一次 send 合并发送的字节上限：队列里连续多帧打成一包发出，
 * 避免每帧一次 send 被 TCP 延迟确认/Nagle 拖慢导致队列堆积丢帧。 */
#define TCP_TX_BATCH_SIZE   2048

extern StreamBufferHandle_t tcp_rx_stream;
extern QueueHandle_t        tcp_tx_queue;
extern SemaphoreHandle_t    tcp_rx_sem;
extern SemaphoreHandle_t    tcp_tx_sem;

uint8_t EthTcpConnect(void);
int EthTcpGetSock(void);
void EthTcpSockReset(void);
int EthTcpRecvPacket(const uint8_t *raw, uint16_t len);
/* MCU → 上位机唯一发送出口：自动加 AP_HEADER(8B) + AP_RESULT(3B) Head。
 * seq 为请求序号：仅【请求→即时应答】与【任务完成的异步上报→原始命令】用它做配对，
 *   REQ 的 seq 由上位机生成，MCU 对即时应答原样回显；任务结束上报回带任务发起命令的 seq
 *   （见 runtime.req_seq）；命中/日志等纯持续上报无对应请求，seq 恒传 0。
 * success=0/1 表示本次操作是否成功；error_code 是本次操作的错误/结果码；
 * payload 为纯业务负载(没有就不传，传 NULL/0)。 */
int EthTcpSendPacket(ap_lora_packet_type_t type, uint16_t seq,
                     uint8_t success, uint8_t error_code,
                     const uint8_t *payload, uint16_t plen);

/* ---- 无 seq（seq=0）：与请求无关的主动上报（命中/日志等） ---- */
/* 成功无数据 */
#define ETH_SEND_OK(type_) \
    EthTcpSendPacket((type_), 0, AP_RESULT_SUCCESS, AP_KIND_OK, NULL, 0)

/* 成功带数据 */
#define ETH_SEND_DATA(type_, data_, len_) \
    EthTcpSendPacket((type_), 0, AP_RESULT_SUCCESS, AP_KIND_OK, (const uint8_t *)(data_), (len_))

/* 失败带数据（数据一般即错误上下文/stat 快照） */
#define ETH_SEND_ERR_DATA(type_, err_, data_, len_) \
    EthTcpSendPacket((type_), 0, AP_RESULT_FAILURE, (err_), (const uint8_t *)(data_), (len_))

/* 失败无数据 */
#define ETH_SEND_ERR(type_, err_) \
    EthTcpSendPacket((type_), 0, AP_RESULT_FAILURE, (err_), NULL, 0)

/* ---- 带 seq：REQ 的即时应答（回显请求序号）及任务完成上报（回带 req_seq）用 ---- */
#define ETH_SEND_OK_SEQ(type_, seq_) \
    EthTcpSendPacket((type_), (seq_), AP_RESULT_SUCCESS, AP_KIND_OK, NULL, 0)

#define ETH_SEND_DATA_SEQ(type_, seq_, data_, len_) \
    EthTcpSendPacket((type_), (seq_), AP_RESULT_SUCCESS, AP_KIND_OK, (const uint8_t *)(data_), (len_))

#define ETH_SEND_ERR_DATA_SEQ(type_, seq_, err_, data_, len_) \
    EthTcpSendPacket((type_), (seq_), AP_RESULT_FAILURE, (err_), (const uint8_t *)(data_), (len_))

#define ETH_SEND_ERR_SEQ(type_, seq_, err_) \
    EthTcpSendPacket((type_), (seq_), AP_RESULT_FAILURE, (err_), NULL, 0)


void EthTcpComInit(void);

/* 任务入口(在 TcpDataProcess.c 实现, FreeRtosHandler 只创建) */
void EthTcpReceiveTaskLoop(void);
void EthTcpProcessTaskLoop(void);
void EthTcpSendTaskLoop(void);
#endif //LORACOPY_TCPDATAPROCESS_H