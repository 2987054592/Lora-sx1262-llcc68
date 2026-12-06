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
/* Queue: 待发送的完整帧(处理 → 发送), 元素 512 字节 */
#define TCP_TX_ITEM_SIZE    512
#define TCP_TX_QUEUE_LEN    4

extern StreamBufferHandle_t tcp_rx_stream;
extern QueueHandle_t        tcp_tx_queue;
extern SemaphoreHandle_t    tcp_rx_sem;
extern SemaphoreHandle_t    tcp_tx_sem;

uint8_t EthTcpConnect(void);
int EthTcpGetSock(void);
void EthTcpSockReset(void);
int EthTcpRecvPacket(const uint8_t *raw, uint16_t len);
/* MCU → 上位机唯一发送出口：自动加 AP_HEADER(8B) + AP_RESULT(3B) Head。
 * success=0/1 表示本次操作是否成功；error_code 是本次操作的错误/结果码；
 * payload 为纯业务负载(没有就不传，传 NULL/0)。 */
int EthTcpSendPacket(ap_lora_packet_type_t type,
                     uint8_t success, uint8_t error_code,
                     const uint8_t *payload, uint16_t plen);

/* 统一发送宏（仅 4 个）：Head 只表达本次操作状态，payload 为纯业务数据 */
/* 成功无数据 */
#define ETH_SEND_OK(type_) \
    EthTcpSendPacket((type_), AP_RESULT_SUCCESS, AP_KIND_OK, NULL, 0)

/* 成功带数据 */
#define ETH_SEND_DATA(type_, data_, len_) \
    EthTcpSendPacket((type_), AP_RESULT_SUCCESS, AP_KIND_OK, (const uint8_t *)(data_), (len_))

/* 失败带数据（数据一般即错误上下文/stat 快照） */
#define ETH_SEND_ERR_DATA(type_, err_, data_, len_) \
    EthTcpSendPacket((type_), AP_RESULT_FAILURE, (err_), (const uint8_t *)(data_), (len_))

/* 失败无数据 */
#define ETH_SEND_ERR(type_, err_) \
    EthTcpSendPacket((type_), AP_RESULT_FAILURE, (err_), NULL, 0)


void EthTcpComInit(void);

/* 任务入口(在 TcpDataProcess.c 实现, FreeRtosHandler 只创建) */
void EthTcpReceiveTaskLoop(void);
void EthTcpProcessTaskLoop(void);
void EthTcpSendTaskLoop(void);
#endif //LORACOPY_TCPDATAPROCESS_H