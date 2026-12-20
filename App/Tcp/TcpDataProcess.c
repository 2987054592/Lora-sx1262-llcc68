//
// Created by 114514 on 2026/11/15.
//

#include "TcpDataProcess.h"
#include "../../common/LoraStruct.h"
#include "../../common/LoraManager.h"
#include "../../App/Flash/bspFlash.h"
#include <lwip/sockets.h>
#include <lwip/netif.h>
#include <lwip/ip_addr.h>
#include <string.h>

#include "queue.h"
#include "semphr.h"

static int g_tcp_sock = -1;   // 全局共享 socket, Connect 建立, Receive/Send 使用

/* ===== FreeRTOS 现成组件: 任务间通信 (不手写 buffer) ===== */
StreamBufferHandle_t tcp_rx_stream;  /* 接收原始字节: Receive -> Process */
QueueHandle_t        tcp_tx_queue;   /* 待发送完整帧: Process -> Send    */
SemaphoreHandle_t    tcp_rx_sem;     /* 计数信号量: 通知 Process 有数据 */
SemaphoreHandle_t    tcp_tx_sem;     /* 计数信号量: 通知 Send 有帧要发  */

/* 初始化任务间通信组件, 必须在创建任务前调用一次 */
void EthTcpComInit(void) {
    if (tcp_rx_stream == NULL) {
        tcp_rx_stream = xStreamBufferCreate(TCP_RX_STREAM_SIZE, 1);
    }
    if (tcp_tx_queue == NULL) {
        tcp_tx_queue = xQueueCreate(TCP_TX_QUEUE_LEN, TCP_TX_ITEM_SIZE);
    }
    if (tcp_rx_sem == NULL) {
        tcp_rx_sem = xSemaphoreCreateCounting(16, 0);
    }
    if (tcp_tx_sem == NULL) {
        tcp_tx_sem = xSemaphoreCreateCounting(TCP_TX_QUEUE_LEN, 0);
    }
}

uint8_t EthTcpConnect(void) {
    const uint8_t *ip;
    uint8_t        port;

    // 关键:确保配置已从 Flash 读入且 CRC 校验通过
    if (!EthCfgInit()) {
        printf("ETH CFG NOT VALID\r\n");
        return 1;   // 配置无效(空扇区/读取失败/CRC失败),中止连接
    }
    ip   = g_ethCfg.serverIp;
    port = g_ethCfg.serverPort;

    // 已有连接则先关旧 socket
    if (g_tcp_sock >= 0) {
        closesocket(g_tcp_sock);
        g_tcp_sock = -1;
    }

    // 组装服务器地址
    struct sockaddr_in server;
    server.sin_family      = AF_INET;
    server.sin_port        = htons(port);
    server.sin_addr.s_addr = htonl(((uint32_t)ip[0] << 24) | ((uint32_t)ip[1] << 16) |
                                   ((uint32_t)ip[2] << 8)  |  (uint32_t)ip[3]);

    // 建 TCP socket
    int sock = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (sock < 0) {
        return 1; // socket 创建失败
    }

    // 建立连接(阻塞,等对端 ACK)
    if (connect(sock, (struct sockaddr *)&server, sizeof(server)) != 0) {
        closesocket(sock);
        return 1; // 连接失败
    }

    /* 关闭 Nagle：命中帧只有 ~295B，逐帧 send 时 Nagle + 对端延迟 ACK
     * 会让每帧白等几十 ms，突发上报直接把发送队列灌满丢帧。 */
    {
        int nodelay = 1;
        setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
    }

    g_tcp_sock = sock;
    return 0; // 连接成功
}

// 供 Receive/Send 取当前 socket
int EthTcpGetSock(void) {
    return g_tcp_sock;
}

// 供 Receive 任务在检测到断开时调用, 把 socket 置为未连接
void EthTcpSockReset(void) {
    if (g_tcp_sock >= 0) {
        closesocket(g_tcp_sock);
        g_tcp_sock = -1;
    }
}

/* ===================== AP_HEADER 协议解析 ===================== */
/* 协议帧 = AP_HEADER(8字节) + payload
 * 字节序: Magic/Length/seq 为小端, PacketType 取低字节(上位机沿用 struct, PC 端 int=4字节)
 * 偏移: 0 MagicNumber(2) | 2 Length(2) | 4 PacketType(低1字节有效)
 *      | 5 seq(2, 上位机把请求序号 OR 进枚举高字节) | 7 reserved(0)
 * seq 只用于 REQ→即时应答 及 任务完成上报→原始命令 的配对,持续上报恒为 0。 */
static uint16_t ApGetMagic(const uint8_t *b) { return (uint16_t)(b[0] | (b[1] << 8)); }
static uint16_t ApGetLength(const uint8_t *b) { return (uint16_t)(b[2] | (b[3] << 8)); }
static uint16_t ApGetType(const uint8_t *b)    { return (uint16_t)b[4]; }
static uint16_t ApGetSeq(const uint8_t *b)     { return (uint16_t)(b[5] | (b[6] << 8)); }

/* 上位机↙下位机: Magic=0x1234 ; 下位机↗上位机: Magic=0x5678 */
#define AP_MAGIC_HOST  0x1234
#define AP_MAGIC_MCU   0x5678
#define AP_HEADER_SIZE 8

/* 单个完整 AP 包解析 + 分发 (由接收逻辑构造缓冲调用) */
static void ApDispatch(ap_lora_packet_type_t type, uint16_t seq,
                       const uint8_t *payload, uint16_t plen) {
    printf("[CMD] type=%u len=%u\r\n", (unsigned)type, (unsigned)plen);   /* 命令追踪:复现上位机操作序列用 */
    switch (type) {
        case AP_PACKET_DEV_INFO_REQ: {
            lora_device_info_t info;
            memset(&info, 0, sizeof(info));
            if (!lora_device_info_get(&info)) {
                printf("DEV_INFO_REQ FAIL\r\n");
                /* Head 独立表达本次查询失败 */
                ETH_SEND_ERR_SEQ(AP_PACKET_DEV_INFO_RSP, seq, AP_KIND_INVALID_PARAM);
            } else {
                printf("DEV_INFO_REQ OK\r\n");
                /* Head(成功) + 纯业务负载 lora_device_info_t */
                ETH_SEND_DATA_SEQ(AP_PACKET_DEV_INFO_RSP, seq, &info, sizeof(info));
            }
            break;
        }
        case AP_PACKET_CH_STATUS_REQ: {
            /* 查询整板芯片状态:无 payload,回固定 4 槽位快照(CH_STATUS_RSP)
             * 依次填充本板芯片号 1=SX1262、5=LLCC68,空槽 chip=0 由 memset 兜底。 */
            lora_ap_ch_status_t st;
            LoraInstance       *inst;
            const uint8_t       chips[4] = { 1, 5, 0xFF, 0xFF }; /* 固定 4 槽位,0xFF=空 */
            uint8_t             i, n = 0;

            memset(&st, 0, sizeof(st));
            for (i = 0; i < 4; i++) {
                if (chips[i] == 0xFF) break;
                inst = lora_get_by_chip(chips[i]);
                if (inst != NULL) {
                    lora_host_fill_stat(inst, 0, &st.ch[n++]);
                }
            }
            st.channel_count = n;
            ETH_SEND_DATA_SEQ(AP_PACKET_CH_STATUS_RSP, seq, &st, sizeof(st));
            break;
        }
        case AP_PACKET_CAD_CFG_REQ: {
            /* CAD 参数配置:作用于所选芯片,后续所有 CAD 任务沿用。
             * 返回 CAD_CFG_RSP + lora_ap_stat_t(快照) */
            lora_ap_cad_cfg_req_t req;
            lora_ap_stat_t        st;
            LoraInstance         *inst;
            if (plen < sizeof(req)) {
                printf("CAD_CFG_REQ LEN ERROR(%u)\r\n", (unsigned)plen);
                break;
            }
            memcpy(&req, payload, sizeof(req));
            inst = lora_get_by_chip(req.chip);
            if (inst == NULL) {
                printf("CAD_CFG_REQ BAD CHIP(%u)\r\n", (unsigned)req.chip);
                st.chip     = req.chip;
                st.kind     = 0;
                st.err_code = AP_KIND_INVALID_CHIP;   /* 6=无效芯片号 */
                st.result   = 1;
                ETH_SEND_ERR_DATA_SEQ(AP_PACKET_CAD_CFG_RSP, seq, st.err_code,
                                      &st, sizeof(st));
                break;
            }
            lora_host_cad_cfg_start(inst, &req, &st);
            if (st.result == 0) {
                ETH_SEND_DATA_SEQ(AP_PACKET_CAD_CFG_RSP, seq, &st, sizeof(st));
            } else {
                ETH_SEND_ERR_DATA_SEQ(AP_PACKET_CAD_CFG_RSP, seq, st.err_code, &st, sizeof(st));
            }
            break;
        }
        case AP_PACKET_CAD_REQ: {
            /* CAD 盲扫(SCAN 动态扫描):定长 lora_ap_cad_req_t 载荷,直接 memcpy;
             * 返回 CAD_RSP + lora_ap_stat_t(kind=0 命令应答/当前统计快照) */
            lora_ap_cad_req_t req;
            lora_ap_stat_t    st;
            LoraInstance     *inst;
            if (plen < sizeof(req)) {
                printf("CAD_REQ LEN ERROR(%u)\r\n", (unsigned)plen);
                break;
            }
            memcpy(&req, payload, sizeof(req));
            printf("[CMD] CAD_REQ chip=%u f=%lu..%lu step=%lu rounds=%u sf0=%u\r\n",
                   (unsigned)req.chip, (unsigned long)req.cfg.freq_start,
                   (unsigned long)req.cfg.freq_stop, (unsigned long)req.cfg.freq_step,
                   (unsigned)req.cfg.exec_times,
                   req.cfg.n_group > 0 ? (unsigned)req.cfg.group[0].sf[0] : 0);
            inst = lora_get_by_chip(req.chip);   /* 目标芯片由上位机载荷指定 */
            if (inst == NULL) {
                printf("CAD_REQ BAD CHIP(%u)\r\n", (unsigned)req.chip);
                st.chip = req.chip;
                st.kind = 0;
                st.err_code = AP_KIND_INVALID_CHIP;   /* 6=无效芯片号 */
                st.result = 1;
                ETH_SEND_ERR_DATA_SEQ(AP_PACKET_CAD_RSP, seq, st.err_code,
                                      &st, sizeof(st));
                break;
            }
            lora_host_cad_start(inst, &req, seq, &st);   /* 受理即绑定 seq:函数内落 runtime.req_seq */
            if (st.result == 0) {
                ETH_SEND_DATA_SEQ(AP_PACKET_CAD_RSP, seq, &st, sizeof(st));
            } else {
                ETH_SEND_ERR_DATA_SEQ(AP_PACKET_CAD_RSP, seq, st.err_code, &st, sizeof(st));
            }
            break;
        }
        case AP_PACKET_MONITOR_REQ: {
            /* 重点监测:完整参数单点固定轮数;返回 MONITOR_RSP + 快照 */
            lora_ap_mg_req_t req;
            lora_ap_stat_t   st;
            LoraInstance    *inst;
            if (plen < sizeof(req)) {
                printf("MONITOR_REQ LEN ERROR(%u)\r\n", (unsigned)plen);
                break;
            }
            memcpy(&req, payload, sizeof(req));
            inst = lora_get_by_chip(req.chip);
            if (inst == NULL) {
                printf("MONITOR_REQ BAD CHIP(%u)\r\n", (unsigned)req.chip);
                st.chip = req.chip;
                st.kind = 0;
                st.err_code = AP_KIND_INVALID_CHIP;
                st.result = 1;
                ETH_SEND_ERR_DATA_SEQ(AP_PACKET_MONITOR_RSP, seq, st.err_code,
                                      &st, sizeof(st));
                break;
            }
            lora_host_monitor_start(inst, &req, seq, &st);   /* 受理即绑定 seq:函数内落 runtime.req_seq */
            if (st.result == 0) {
                ETH_SEND_DATA_SEQ(AP_PACKET_MONITOR_RSP, seq, &st, sizeof(st));
            } else {
                ETH_SEND_ERR_DATA_SEQ(AP_PACKET_MONITOR_RSP, seq, st.err_code, &st, sizeof(st));
            }
            break;
        }
        case AP_PACKET_GUARD_REQ: {
            /* 控守:完整参数单点长期值守(exec_times=0 无限轮);返回 GUARD_RSP + 快照 */
            lora_ap_mg_req_t req;
            lora_ap_stat_t   st;
            LoraInstance    *inst;
            if (plen < sizeof(req)) {
                printf("GUARD_REQ LEN ERROR(%u)\r\n", (unsigned)plen);
                break;
            }
            memcpy(&req, payload, sizeof(req));
            inst = lora_get_by_chip(req.chip);
            if (inst == NULL) {
                printf("GUARD_REQ BAD CHIP(%u)\r\n", (unsigned)req.chip);
                st.chip = req.chip;
                st.kind = 0;
                st.err_code = AP_KIND_INVALID_CHIP;
                st.result = 1;
                ETH_SEND_ERR_DATA_SEQ(AP_PACKET_GUARD_RSP, seq, st.err_code,
                                      &st, sizeof(st));
                break;
            }
            lora_host_guard_start(inst, &req, seq, &st);   /* 受理即绑定 seq:函数内落 runtime.req_seq */
            if (st.result == 0) {
                ETH_SEND_DATA_SEQ(AP_PACKET_GUARD_RSP, seq, &st, sizeof(st));
            } else {
                ETH_SEND_ERR_DATA_SEQ(AP_PACKET_GUARD_RSP, seq, st.err_code, &st, sizeof(st));
            }
            break;
        }
        case AP_PACKET_STOP_REQ: {
            /* 停止:载荷 1B 目标芯片号(缺省 0 即 LLCC68);回 STOP_RSP 带当前统计快照(running=0) */
            lora_ap_stat_t     st;
            LoraInstance      *inst;
            lora_ap_stop_req_t req;
            if (plen < sizeof(req)) {
                printf("STOP_REQ LEN ERROR(%u)\r\n", (unsigned)plen);
                break;
            }
            memcpy(&req, payload, sizeof(req));
            inst = lora_get_by_chip(req.chip);
            if (inst == NULL) {
                printf("STOP_REQ BAD CHIP(%u)\r\n", (unsigned)req.chip);
                st.chip = req.chip;
                st.kind = 0;
                st.err_code = AP_KIND_INVALID_CHIP;
                st.result = 1;
                ETH_SEND_ERR_DATA_SEQ(AP_PACKET_STOP_RSP, seq, st.err_code,
                                      &st, sizeof(st));
                break;
            }
            lora_host_stop(inst, &st);
            if (st.result == 0) {
                ETH_SEND_DATA_SEQ(AP_PACKET_STOP_RSP, seq, &st, sizeof(st));
            } else {
                ETH_SEND_ERR_DATA_SEQ(AP_PACKET_STOP_RSP, seq, st.err_code, &st, sizeof(st));
            }
            break;
        }

        case AP_PACKET_TX_REQ: {
            /* TX 持续发送:定长 lora_ap_tx_req_t 载荷,唯一指定参数+数据;
             * 返回 TX_RSP + lora_ap_tx_stat_t(kind=0 命令应答/累计总包数快照) */
            lora_ap_tx_req_t req;
            lora_ap_tx_stat_t st;
            LoraInstance    *inst;
            if (plen < sizeof(req)) {
                printf("TX_REQ LEN ERROR(%u)\r\n", (unsigned)plen);
                break;
            }
            memcpy(&req, payload, sizeof(req));
            printf("[CMD] TX_REQ chip=%u freq=%lu sf=%u dbm=%d interval=%u len=%u\r\n",
                   (unsigned)req.chip, (unsigned long)req.freq_hz, (unsigned)req.sf,
                   (int)req.tx_dbm, (unsigned)req.interval_ms, (unsigned)req.payload_len);
            inst = lora_get_by_chip(req.chip);
            if (inst == NULL) {
                printf("TX_REQ BAD CHIP(%u)\r\n", (unsigned)req.chip);
                memset(&st, 0, sizeof(st));
                st.chip     = req.chip;
                st.kind     = 0;
                st.err_code = AP_KIND_INVALID_CHIP;   /* 6=无效芯片号 */
                st.result   = 1;
                st.tick_ms  = HAL_GetTick();
                ETH_SEND_ERR_DATA_SEQ(AP_PACKET_TX_RSP, seq, st.err_code,
                                      &st, sizeof(st));
                break;
            }
            lora_host_tx_start(inst, &req, seq, &st);   /* 受理即绑定 seq:函数内落 runtime.req_seq */
            if (st.result == 0) {
                ETH_SEND_DATA_SEQ(AP_PACKET_TX_RSP, seq, &st, sizeof(st));
            } else {
                ETH_SEND_ERR_DATA_SEQ(AP_PACKET_TX_RSP, seq, st.err_code, &st, sizeof(st));
            }
            break;
        }
        case AP_PACKET_TX_STOP_REQ: {
            /* 停止 TX:载荷 1B 目标芯片号;回 TX_STOP_RSP 带累计总包数快照 */
            lora_ap_tx_stat_t st;
            LoraInstance     *inst;
            lora_ap_stop_req_t req;
            if (plen < sizeof(req)) {
                printf("TX_STOP_REQ LEN ERROR(%u)\r\n", (unsigned)plen);
                break;
            }
            memcpy(&req, payload, sizeof(req));
            inst = lora_get_by_chip(req.chip);
            if (inst == NULL) {
                printf("TX_STOP_REQ BAD CHIP(%u)\r\n", (unsigned)req.chip);
                memset(&st, 0, sizeof(st));
                st.chip     = req.chip;
                st.kind     = 0;
                st.err_code = AP_KIND_INVALID_CHIP;
                st.result   = 1;
                st.tick_ms  = HAL_GetTick();
                ETH_SEND_ERR_DATA_SEQ(AP_PACKET_TX_STOP_RSP, seq, st.err_code,
                                      &st, sizeof(st));
                break;
            }
            lora_host_tx_stop(inst, &st);
            if (st.result == 0) {
                ETH_SEND_DATA_SEQ(AP_PACKET_TX_STOP_RSP, seq, &st, sizeof(st));
            } else {
                ETH_SEND_ERR_DATA_SEQ(AP_PACKET_TX_STOP_RSP, seq, st.err_code, &st, sizeof(st));
            }
            break;
        }

        case AP_PACKET_SET_ETH_REQ: {
            /* 参考串口 0xDE: 校验 CRC -> 写 Flash -> 回复 RSP -> 重启 */
            LoraEthHeader ethHeader;
            uint8_t result = 1;                  /* 0=成功 */
            uint8_t fail_code = AP_KIND_OK;      /* 失败原因，进 AP_RESULT.head */

            if (plen < sizeof(LoraEthHeader)) {
                printf("SET_ETH LEN ERROR\r\n");
                fail_code = AP_KIND_INVALID_PARAM;
            } else {
                memset(&ethHeader, 0, sizeof(ethHeader));
                memcpy(&ethHeader, payload, sizeof(LoraEthHeader));
                if (ethHeader.crc != (uint8_t)crc32((uint8_t *)&ethHeader, sizeof(ethHeader) - 1)) {
                    printf("SET_ETH CRC ERROR\r\n");
                    fail_code = AP_KIND_CRC_ERROR;
                } else if (!FlashWriteEthData(&ethHeader)) {
                    printf("SET_ETH WRITE FAILED\r\n");
                    fail_code = AP_KIND_FLASH_FAIL;
                } else {
                    printf("SET_ETH WRITE SUCCESS\r\n");
                    result = 0;
                }
            }
            /* 回 RSP: head 给 success/errorCode，payload 仍保留 1 字节 result（失败也带） */
            if (result == 0) {
                ETH_SEND_DATA_SEQ(AP_PACKET_SET_ETH_RSP, seq, &result, sizeof(result));
            } else {
                ETH_SEND_ERR_DATA_SEQ(AP_PACKET_SET_ETH_RSP, seq, fail_code, &result, sizeof(result));
            }
            if (result == 0) {
                vTaskDelay(pdMS_TO_TICKS(50));   /* 让 RSP 先发出去 */
                printf("RESTART MCU\r\n");
                HAL_GPIO_WritePin(GPIOI, GPIO_PIN_1, GPIO_PIN_RESET);   /* 拉低复位 */
                { volatile uint32_t d; for(d=0; d<0x20000; d++); }      /* 短延时 */
                HAL_GPIO_WritePin(GPIOI, GPIO_PIN_1, GPIO_PIN_SET);     /* 拉高释放 */
                { volatile uint32_t d; for(d=0; d<0x20000; d++); }
                vTaskDelay(10);
                __set_FAULTMASK(1);
                NVIC_SystemReset();
            }
            break;
        }
        case AP_PACKET_ETH_INFO_REQ: {
            if (!EthCfgInit()) {
                printf("ETH_INFO_REQ FAIL\r\n");
                /* Head 独立表达本次查询失败 */
                ETH_SEND_ERR_SEQ(AP_PACKET_ETH_INFO_RSP, seq, AP_KIND_INVALID_PARAM);
            } else {
                printf("ETH_INFO_REQ OK\r\n");
                /* Head(成功) + 纯业务负载 LoraEthHeader */
                ETH_SEND_DATA_SEQ(AP_PACKET_ETH_INFO_RSP, seq, &g_ethCfg, sizeof(g_ethCfg));
            }
            break;
        }

        case AP_PACKET_OTA_HEADER_REQ:    /* TODO */ break;
        case AP_PACKET_OTA_PACKET_REQ:    /* TODO */ break;

        case AP_PACKET_REQ_RESET_REQ: {
            /* 先通知上位机已收到重启命令, 再复位 MCU */
            ETH_SEND_OK_SEQ(AP_PACKET_REQ_RESET_RSP, seq);
            vTaskDelay(pdMS_TO_TICKS(50));   /* 给发送任务时间把 RSP 发出去 */
            printf("RESTART MCU\r\n");
            HAL_GPIO_WritePin(GPIOI, GPIO_PIN_1, GPIO_PIN_RESET);   /* 拉低复位 */
            { volatile uint32_t d; for(d=0; d<0x20000; d++); }      /* 短延时 */
            HAL_GPIO_WritePin(GPIOI, GPIO_PIN_1, GPIO_PIN_SET);     /* 拉高释放 */
            { volatile uint32_t d; for(d=0; d<0x20000; d++); }
            vTaskDelay(10);
            __set_FAULTMASK(1);
            NVIC_SystemReset();
            break;
        }

        case AP_PACKET_DEV_INFO_RSP:
        case AP_PACKET_CH_STATUS_RSP:
        case AP_PACKET_CAD_RSP:
        case AP_PACKET_MONITOR_RSP:
        case AP_PACKET_GUARD_RSP:
        case AP_PACKET_STOP_RSP:
        case AP_PACKET_TX_RSP:
        case AP_PACKET_TX_STOP_RSP:
        case AP_PACKET_SET_ETH_RSP:
        case AP_PACKET_ETH_INFO_RSP:
        case AP_PACKET_OTA_HEADER_RSP:
        case AP_PACKET_OTA_PACKET_RSP:
        case AP_PACKET_REQ_RESET_RSP:
        case AP_PACKET_REQ_ACK:
        case AP_PACKET_LOG:
        case AP_PACKET_TASK_FINISHED:
            break;  /* 这些是回复/日志, 设备作为客户端一般不主动收 */

        default:
            /* AP_PACKET_UNKNOWN 或未定义类型 */
            break;
    }
    (void)payload; (void)plen; (void)seq;
}

/* ================= 解包状态机(Process 任务内部缓冲) ================= */
/* TCP 字节流 -> 拼入缓冲 -> 按 AP_HEADER Length 切出完整帧 -> ApDispatch */
static uint8_t  g_rxBuf[TCP_RX_STREAM_SIZE];
static uint16_t g_rxLen = 0;

/* 喂入原始字节, 内部处理粘包/半包, 解出完整帧后调用 ApDispatch
 * raw: socket 或 stream 取出的原始字节流  len: 字节数 */
int EthTcpRecvPacket(const uint8_t *raw, uint16_t len) {
    uint16_t i;
    for (i = 0; i < len; i++) {
        g_rxBuf[g_rxLen++] = raw[i];
        if (g_rxLen >= TCP_RX_STREAM_SIZE) {
            g_rxLen = 0;    /* 溢出保护 */
        }
    }

    /* 尝试从缓冲中解析出所有完整帧 */
    uint16_t off = 0;
    while (g_rxLen - off >= AP_HEADER_SIZE) {
        const uint8_t *hdr = g_rxBuf + off;
        if (ApGetMagic(hdr) != AP_MAGIC_HOST && ApGetMagic(hdr) != AP_MAGIC_MCU) {
            off++;              /* 找帧同步 */
            continue;
        }
        uint16_t flen = ApGetLength(hdr);
        if (flen < AP_HEADER_SIZE || flen > TCP_RX_STREAM_SIZE) {
            off++;              /* 非法长度, 丢一字节 */
            continue;
        }
        if (g_rxLen - off < flen) {
            break;              /* 半包, 等下次数据 */
        }
        /* 完整一帧 -> 分发 */
        ap_lora_packet_type_t type = (ap_lora_packet_type_t)ApGetType(hdr);
        ApDispatch(type, ApGetSeq(hdr), g_rxBuf + off + AP_HEADER_SIZE, flen - AP_HEADER_SIZE);
        off += flen;
    }

    /* 把未消费的数据移到缓冲头部 */
    if (off > 0) {
        uint16_t remain = g_rxLen - off;
        if (remain > 0) memmove(g_rxBuf, g_rxBuf + off, remain);
        g_rxLen = remain;
    }
    return 0;
}

/* 进程任务向 Send 任务投递一帧(必须 ≤ 队列元素大小), 阻塞等待队列空位 */
static int ApTxEnqueue(ap_lora_packet_type_t type, uint16_t seq,
                       uint8_t success, uint8_t error_code,
                       const uint8_t *payload, uint16_t plen) {
    const uint16_t result_len = sizeof(ap_result_t);
    if (plen > (TCP_TX_ITEM_SIZE - AP_HEADER_SIZE - result_len)) {
        return -1;
    }
    uint8_t frame[TCP_TX_ITEM_SIZE];
    uint16_t total = (uint16_t)(AP_HEADER_SIZE + result_len + plen);

    frame[0] = AP_MAGIC_MCU & 0xFF;           frame[1] = (AP_MAGIC_MCU >> 8) & 0xFF;
    frame[2] = total & 0xFF;                  frame[3] = (total >> 8) & 0xFF;
    frame[4] = (uint8_t)type;                 frame[5] = seq & 0xFF;
    frame[6] = (seq >> 8) & 0xFF;             frame[7] = 0;

    /* AP_RESULT Head：offset 8 = success, offset 9 = mcu0(恒0), offset 10 = errorCode */
    frame[8] = success ? AP_RESULT_SUCCESS : AP_RESULT_FAILURE;
    frame[9] = 0;   /* mcu0 恒为 0 */
    frame[10] = error_code;

    if (plen > 0 && payload != NULL) {
        memcpy(frame + AP_HEADER_SIZE + result_len, payload, plen);
    }
    /* 命中上报是突发流：队列满时等待发送任务排出空位，避免直接丢帧；
     * 仍失败才丢弃并打印计数（此前完全静默，现场表现为上位机少收很多命中）。 */
    if (xQueueSend(tcp_tx_queue, frame, pdMS_TO_TICKS(100)) != pdPASS) {
        static uint32_t s_tx_drop_cnt = 0;
        s_tx_drop_cnt++;
        if (s_tx_drop_cnt <= 5 || (s_tx_drop_cnt % 50) == 0) {
            printf("ETH TX DROP type=%u drops=%lu\r\n",
                   (unsigned)type, (unsigned long)s_tx_drop_cnt);
        }
        return -1;
    }
    xSemaphoreGive(tcp_tx_sem);   /* 唤醒 Send 任务 */
    return 0;
}

/* ================= 任务入口 (FreeRtosHandler 只创建) ================= */

/* 接收任务: 只管 recv 原始字节 -> 放进 tcp_rx_stream (生产) */
void EthTcpReceiveTaskLoop(void) {
    uint8_t tmp[512];
    for (;;) {
        int sock = EthTcpGetSock();
        if (sock < 0) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        int n = recv(sock, tmp, sizeof(tmp), 0);
        if (n > 0) {
            xStreamBufferSend(tcp_rx_stream, tmp, (size_t)n, 0);
            xSemaphoreGive(tcp_rx_sem);   /* 信号量唤醒 Process */
        } else if (n <= 0) {
            /* 断开: 交给上层处理(发送方重置) */
            printf("ETH TCP DISCONNECTED\r\n");
            EthTcpSockReset();
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

/* 处理任务: 阻塞等信号量(不是轮询), Data来 -> 唤醒 -> 非阻塞读空 stream -> 解包/分派 */
void EthTcpProcessTaskLoop(void) {
    uint8_t tmp[512];
    for (;;) {
        /* 让出CPU, 直到 rx 信号量被 Release 才醒来 */
        xSemaphoreTake(tcp_rx_sem, portMAX_DELAY);
        /* 取出当前所有可读数据(非阻塞) */
        for (;;) {
            size_t n = xStreamBufferReceive(tcp_rx_stream, tmp, sizeof(tmp), 0);
            if (n == 0) break;          /* 取空 */
            EthTcpRecvPacket(tmp, (uint16_t)n);
        }
    }
}

/* 发送任务: 阻塞等 tx 信号量, 一次取空队列里已排队的多帧拼成一批 send。
 * 帧之间本来就是同一条 TCP 流，上位机按 AP_HEADER 的 Length 逐帧切分，
 * 合并发送不会改变协议语义，但能把突发上报的吞吐拉满。 */
void EthTcpSendTaskLoop(void) {
    static uint8_t txbuf[TCP_TX_BATCH_SIZE];
    uint8_t frame[TCP_TX_ITEM_SIZE];
    for (;;) {
        /* 让出CPU, 直到 tx 信号量被 Release 才醒来 */
        xSemaphoreTake(tcp_tx_sem, portMAX_DELAY);
        for (;;) {
            uint16_t totalLen = 0;
            /* 一次尽量把队列里连续的帧装进 txbuf（留出一个元素的空间防越界） */
            while (totalLen + TCP_TX_ITEM_SIZE <= TCP_TX_BATCH_SIZE) {
                if (xQueueReceive(tcp_tx_queue, frame, 0) != pdPASS) {
                    break;
                }
                uint16_t flen = ApGetLength(frame);
                if (flen == 0 || flen > TCP_TX_ITEM_SIZE) {
                    continue;
                }
                memcpy(txbuf + totalLen, frame, flen);
                totalLen = (uint16_t)(totalLen + flen);
            }
            if (totalLen == 0) {
                break;
            }
            int sock = EthTcpGetSock();
            {
                static uint32_t s_tx_frames = 0;
                s_tx_frames++;
                printf("ETH TX #%lu bytes=%u sock=%d\r\n",
                       (unsigned long)s_tx_frames, (unsigned)totalLen, sock);
            }
            if (sock >= 0) {
                /* TCP 可能只发出去一部分：必须把剩余字节补发完整，
                 * 否则后面的帧会跟着错位/截断。 */
                uint16_t sent = 0;
                while (sent < totalLen) {
                    int n = send(sock, txbuf + sent, totalLen - sent, 0);
                    if (n <= 0) {
                        printf("ETH TCP SEND FAILED total=%u sent=%u\r\n",
                               (unsigned)totalLen, (unsigned)sent);
                        EthTcpSockReset();
                        break;
                    }
                    sent = (uint16_t)(sent + n);
                }
            }
            /* 队列里还有剩余（超过一批）就立刻继续发，不等下次信号量 */
            if (uxQueueMessagesWaiting(tcp_tx_queue) == 0) {
                break;
            }
        }
    }
}

/* 供任意外部代码把数据发到网络: 拼帧入发送队列(Send 任务会送出) */
int EthTcpSendPacket(ap_lora_packet_type_t type, uint16_t seq, uint8_t success, uint8_t error_code,
                     const uint8_t *payload, uint16_t plen) {
    return ApTxEnqueue(type, seq, success, error_code, payload, plen);
}