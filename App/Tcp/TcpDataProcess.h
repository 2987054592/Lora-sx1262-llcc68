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
/* MCU → 上位机唯一发送出口：自动加 AP_RESULT(2B) 信封 */
int EthTcpSendPacket(ap_lora_packet_type_t type,
                     uint8_t success, uint8_t kind,
                     const uint8_t *payload, uint16_t plen);

/* 所有上报统一走这些宏，避免每个调用点自己拼 success/kind */
#define ETH_SEND_STAT(type_, st_) do {                                        \
    uint8_t s_, k_; ap_result_from_stat(&(st_), &s_, &k_);                    \
    EthTcpSendPacket((type_), s_, k_, (const uint8_t *)&(st_), sizeof(st_));  \
} while (0)

#define ETH_SEND_TXSTAT(type_, st_) do {                                      \
    uint8_t s_, k_; ap_result_from_tx_stat(&(st_), &s_, &k_);                 \
    EthTcpSendPacket((type_), s_, k_, (const uint8_t *)&(st_), sizeof(st_));  \
} while (0)

#define ETH_SEND_OK(type_) \
    EthTcpSendPacket((type_), AP_RESULT_SUCCESS, AP_KIND_OK, NULL, 0)

void EthTcpComInit(void);

/* 任务入口(在 TcpDataProcess.c 实现, FreeRtosHandler 只创建) */
void EthTcpReceiveTaskLoop(void);
void EthTcpProcessTaskLoop(void);
void EthTcpSendTaskLoop(void);
#endif //LORACOPY_TCPDATAPROCESS_H