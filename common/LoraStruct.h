//
// Created by 114514 on 2026/11/10.
//

#ifndef LORACOPY_LORASTRUCT_H
#define LORACOPY_LORASTRUCT_H
#include "stm32f4xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

typedef struct __SPI_HandleTypeDef SPI_HandleTypeDef;
typedef struct {
    GPIO_TypeDef *Gpio; //GPIO端口
    uint16_t pin;  //Pin引脚
}GpioPin;

/* ============================ 芯片类型 ============================ */
typedef enum {
    LORA_CHIP_SX1262 = 0,   /**< Semtech SX1262 */
    LORA_CHIP_LLCC68        /**< Semtech LLCC68  */
} lora_chip_t;

/* ============================ 中性枚举（与具体库解耦） ============================ */
typedef enum {
    LORA_SF_5 = 5, LORA_SF_6, LORA_SF_7, LORA_SF_8,
    LORA_SF_9, LORA_SF_10, LORA_SF_11, LORA_SF_12
} lora_sf_t;

typedef enum {
    LORA_BW_125K = 0x04, LORA_BW_250K = 0x05, LORA_BW_500K = 0x06
} lora_bw_t;

typedef enum {
    LORA_CR_4_5 = 0x01, LORA_CR_4_6 = 0x02, LORA_CR_4_7 = 0x03, LORA_CR_4_8 = 0x04
} lora_cr_t;

typedef enum {
    LORA_CRC_DISABLE = 0, LORA_CRC_ENABLE
} lora_crc_t;

typedef enum {
    LORA_IQ_NORMAL = 0, LORA_IQ_INVERTED
} lora_iq_t;

typedef enum {
    LORA_HEADER_EXPLICIT = 0, LORA_HEADER_IMPLICIT
} lora_header_t;

typedef enum {
    LORA_LDRO_DISABLE = 0, LORA_LDRO_ENABLE
} lora_ldro_t;

typedef enum {
    LORA_CAD_SYMBOL_1 = 0, LORA_CAD_SYMBOL_2, LORA_CAD_SYMBOL_4,
    LORA_CAD_SYMBOL_8, LORA_CAD_SYMBOL_16
} lora_cad_sym_t;

typedef enum {
    LORA_CAD_EXIT_ONLY = 0, LORA_CAD_EXIT_RX
} lora_cad_exit_t;

/* ---- 芯片底层模式（与 DriverLib 状态机映射） ---- */
typedef enum {
    LORA_RADIO_IDLE = 0, LORA_RADIO_CAD, LORA_RADIO_RX, LORA_RADIO_TX
} lora_radio_t;

/* ---- 芯片中断掩码（位定义与 SX1262/LLCC68 驱动 IRQ 对齐） ---- */
typedef enum {
    LORA_IRQ_NONE              = 0x0000,    /**< 不映射任何中断 */
    LORA_IRQ_TX_DONE           = (1 << 0),  /**< 发送完成 */
    LORA_IRQ_RX_DONE           = (1 << 1),  /**< 接收完成 */
    LORA_IRQ_PREAMBLE_DETECTED = (1 << 2),  /**< 检测到前导码 */
    LORA_IRQ_SYNC_WORD_VALID   = (1 << 3),  /**< 同步字有效 */
    LORA_IRQ_HEADER_VALID      = (1 << 4),  /**< 报头有效 */
    LORA_IRQ_HEADER_ERR        = (1 << 5),  /**< 报头错误 */
    LORA_IRQ_CRC_ERR           = (1 << 6),  /**< CRC 校验错误 */
    LORA_IRQ_CAD_DONE          = (1 << 7),  /**< CAD 检测结束 */
    LORA_IRQ_CAD_DETECTED      = (1 << 8),  /**< CAD 检测到信号 */
    LORA_IRQ_TIMEOUT           = (1 << 9),  /**< 接收/发送超时 */
    LORA_IRQ_ALL               = (LORA_IRQ_TX_DONE | LORA_IRQ_RX_DONE |
                                  LORA_IRQ_PREAMBLE_DETECTED | LORA_IRQ_SYNC_WORD_VALID |
                                  LORA_IRQ_HEADER_VALID | LORA_IRQ_HEADER_ERR |
                                  LORA_IRQ_CRC_ERR | LORA_IRQ_CAD_DONE |
                                  LORA_IRQ_CAD_DETECTED | LORA_IRQ_TIMEOUT), /**< 驱动定义的全部中断（0x03FF） */
    /**< 终止类事件:只映射这些到 DIO1,避免包传输中途读 SPI */
    LORA_IRQ_TERMINAL          = (LORA_IRQ_TX_DONE | LORA_IRQ_RX_DONE |
                                  LORA_IRQ_HEADER_ERR | LORA_IRQ_CRC_ERR | LORA_IRQ_TIMEOUT),

    /* DIO1 引脚映射:终态事件 + CAD 完成/检出。
     * 只开终态时 CAD_DONE/CAD_DETECTED 不会拉 DIO1,扫描永远等不到中断。
     * CAD 事件只在芯片处于 CAD 模式时产生,连续收发(非 CAD)下不触发,不受影响。 */
    LORA_IRQ_DIO1              = (LORA_IRQ_TERMINAL |
                                  LORA_IRQ_CAD_DONE | LORA_IRQ_CAD_DETECTED),
} lora_irq_mask_t;

/* ---- 业务阶段 ---- */
typedef enum {
    LORA_PHASE_IDLE = 0, LORA_PHASE_SCAN, LORA_PHASE_MONITOR, LORA_PHASE_GUARD
} lora_phase_t;

/* ============================ LoRa 参数分组 ============================ */
typedef struct {
    lora_sf_t   sf;     /**< 扩频因子 */
    lora_bw_t   bw;     /**< 带宽     */
    lora_cr_t   cr;     /**< 编码率   */
    lora_ldro_t ldro;   /**< 低速优化 */
} LoraModParams;

typedef struct {
    uint16_t      preamble_len;   /**< 前导码长度 */
    lora_header_t header;         /**< 显式/隐式头 */
    uint8_t       payload_len;    /**< 固定负载长度 */
    lora_crc_t    crc;            /**< CRC 开关 */
    lora_iq_t     iq;             /**< IQ 极性 */
} LoraPktParams;

typedef struct {
    lora_cad_sym_t symbol_num;   /**< CAD 符号数 */
    uint8_t        det_peak;     /**< 检出峰值 */
    uint8_t        det_min;      /**< 最小检出值 */
    lora_cad_exit_t exit_mode;   /**< CAD 退出模式 */
    uint32_t       timeout;      /**< 超时 */
} LoraCadParams;

typedef struct {
    uint32_t freq_hz;        /**< 中心频率 Hz */
    int8_t   tx_dbm;         /**< 发射功率 dBm */
    uint16_t sync_word;      /**< LoRa 同步字 */
    uint8_t  rx_gain;        /**< 接收增益 0/1/2 */
    uint8_t  ocp;            /**< 过流保护加流值 */
    uint8_t  symb_num_timeout; /**< 接收符号超时 */
    uint8_t  reg_mode;       /**< 0=LDO 1=DC_DC 预留 */
} LoraRfParams;

/* ============================ 前向声明 ============================ */
typedef struct _LoraInstance LoraInstance;
typedef struct _ap_lora_runtime ap_lora_runtime_t;

/* ============================ 硬件（1:1 引脚绑定） ============================ */
typedef struct {
    SPI_HandleTypeDef* spi;  /**< SPI 句柄 */
    GpioPin cs;              /**< 片选 */
    GpioPin reset;           /**< 复位（原 rest） */
    GpioPin busy;            /**< BUSY 状态 */
    GpioPin dio1;            /**< DIO1 中断 */
}LoraConfig;
typedef LoraConfig LoraHw;

/* ============================ 扫描计划 / 结果 ============================ */
typedef struct {
    uint32_t       freq_hz;      /**< 频点 */
    lora_sf_t      sf;
    lora_bw_t      bw;
    lora_cr_t      cr;
    lora_crc_t     crc;
    lora_iq_t      iq;
    uint8_t        payload_len;
    lora_cad_sym_t cad_sym;
} lora_scan_item_t;

typedef struct {
    uint8_t  tried;          /**< 1=已扫 */
    uint8_t  found;          /**< 1=命中 */
    int16_t  rssi;
    int8_t   snr;
    uint8_t  frame_cnt;
    uint32_t last_seen_ms;
} lora_scan_result_t;

/* ============================ 动态扫描配置（上位机下发，替代静态表） ============================ */
/* 遍历顺序（已确认）：轮数 → 带宽分组(BW) → 组内SF → 频率（最内层）。
 * 一轮 = freq 从 start 到 stop 全扫 → 换组内下一个 SF → … → 组内 SF 全换完
 *        → 换下一个带宽分组 → 全部组合扫完计 1 轮。 */

#define LORA_DYN_MAX_GROUP  4   /**< 带宽分组上限 */
#define LORA_DYN_MAX_SF     8   /**< 单分组内 SF 集合上限 */
#define LORA_DYN_MAX_ITEMS  2048/**< 动态展开总条目上限（idx 反推越界保护） */

typedef struct {
    uint8_t bw;         /**< 带宽 lora_bw_t */
    uint8_t n_sf;       /**< 组内 SF 个数（裁剪后） */
    uint8_t sf[8];      /**< SF 集合（裁剪后有效项） */
} lora_scan_bw_group_t;

typedef struct {
    uint32_t freq_start;        /**< 起始频率 Hz */
    uint32_t freq_stop;         /**< 终止频率 Hz */
    uint32_t freq_step;         /**< CAD 步进 Hz（频率最内层间距） */
    uint16_t exec_times;        /**< CAD 执行次数 = 全表遍历轮数上限（0=无限，仅控守用） */
    uint8_t  n_group;           /**< 带宽分组数（≤LORA_DYN_MAX_GROUP） */
    lora_scan_bw_group_t group[LORA_DYN_MAX_GROUP];
    /* CAD 参数：SCAN 用默认值；MONITOR/GUARD 由命令单独下发覆盖 */
    uint8_t  cad_symb_nb;       /**< CAD 符号数（lora_cad_sym_t） */
    uint8_t  cad_det_peak;      /**< CAD 检出峰值 */
    uint8_t  cad_det_min;       /**< CAD 最小检出值 */
    uint32_t cad_timeout;       /**< CAD 超时 ms */
    /* 派生量（解析后算好，状态机直接用） */
    uint32_t n_freq;            /**< 频率点数 */
    uint16_t group_total_sf;    /**< Σ 各分组 n_sf（每频点的组合数） */
    uint16_t total;             /**< 一轮总数 = n_freq × group_total_sf */
} lora_scan_config_t;

/* ============================ 运行时（与实例双向指针互指，1:1） ============================ */
/* runtime 只承载"业务状态机 + 数据"(phase/radio/running/扫描表与结果)，
 * 硬件动作(写参数/发 CAD/读 RSSI)一律直接调 LoraDevice 的 lora_* 系列,
 * 多态已在 LoraDevice 内按 inst->chip 完成,这里不放重复的函数指针。 */
struct _ap_lora_runtime {
    LoraInstance *inst;         /**< 反向指回芯片实例 */

    lora_radio_t radio;         /**< 业务层认为芯片当前所在模式(CAD/RX/IDLE) */
    lora_phase_t phase;         /**< 业务阶段 */
    uint8_t      running;

    const lora_scan_item_t *scan_table;    /**< 【兼容字段】静态扫描表(未用,动态配置后恒为 NULL) */
    lora_scan_config_t      dyn_cfg;       /**< 动态扫描配置(上位机下发 / 模拟下发,状态机唯一数据源) */
    lora_scan_result_t     *scan_result;   /**< 扫描结果表(按 LORA_DYN_MAX_ITEMS 预留) */
    uint16_t               table_len;      /**< 当前任务总条目 = dyn_cfg.total(cfg 载入后同步) */
    uint16_t               table_idx;      /**< 单游标：SCAN 扫描推进 / MONITOR/GUARD 固定 */
    uint16_t               lock_idx;       /**< 锁定项序号:MONITOR/GUARD 固定游标(SCAN 不用) */
    uint16_t               round_cnt;      /**< 当前累计轮数(MONITOR/GUARD 用) */
    uint16_t               round_limit;    /**< 轮数上限:MONITOR 有限值,GUARD=0 表示无限 */
    uint32_t               rx_timeout_ms;  /**< RX 确认窗软超时(ms):防假阳性后 RX 挂死 */

    /* 测试编排(本地无上位机时的自动流程,后续按上位机指令替换):
     *   test_auto=1 时 SCAN 完自动进 MONITOR → GUARD → 循环 */
    uint8_t                test_auto;
    uint8_t                test_stage;     /**< 0=SCAN 1=MONITOR 2=GUARD */

    uint16_t cal_freq_lo_mhz;
    uint16_t cal_freq_hi_mhz;
};

/* ============================ 芯片实例 ============================ */
struct _LoraInstance {
    lora_chip_t chip;           /**< 芯片类型 */
    LoraHw      hw;             /**< 硬件引脚 */

    LoraModParams mod;          /**< 调制参数 */
    LoraPktParams pkt;          /**< 帧参数 */
    LoraCadParams cad;          /**< CAD 参数 */
    LoraRfParams  rf;           /**< 射频参数 */

    void               *context;  /**< sx1262_handle_t / llcc68_handle_t */
    volatile uint8_t    ready;    /**< 1=芯片初始化完成;IRQ 任务据此丢弃复位/上电毛刺中断 */
    ap_lora_runtime_t  *rt;       /**< 专属运行时（1:1） */
    TaskHandle_t        task;     /**< 芯片专属业务任务(读包/参数调度),不是中断标记任务 */
    SemaphoreHandle_t   irq_sem;  /**< DIO1 信号量 */

    uint8_t  *rx_buf;             /**< 接收缓冲(bind 时指向驱动接收区) */
    uint16_t rx_len;
    uint8_t  rx_active_buf[32];   /**< 实例内成果缓冲:回调写入,业务任务读取(替代全局 g_rx_buf) */
    uint8_t  rx_valid;            /**< 收到合法包标志(替代全局 g_rx_valid) */
    uint16_t irq_status;          /**< 本次 DIO1 中断触发的事件位(回调累计,动作层消费) */
    void (*callBack)(uint16_t type, uint8_t *buf, uint16_t len);   /* 驱动 IRQ 事件回调 */
};
typedef struct {
    uint8_t serverIp[4];
    uint8_t serverPort;
    uint8_t ip[4];
    uint8_t gateway[4];
    uint8_t netMask[4];
    uint8_t mac[6];
    uint8_t crc;
}LoraEthHeader;
typedef enum
{
    /* ---------------- 设备级指令 / 返回 ---------------- */

            AP_PACKET_DEV_INFO_REQ = 0,     /**< 查询设备信息（上位机 → 下位机） */
            AP_PACKET_DEV_INFO_RSP,     /**< 设备信息返回（下位机 → 上位机） */

            /* ---------------- 通道状态 ---------------- */

            AP_PACKET_CH_STATUS_REQ,    /**< 查询通道状态（上位机 → 下位机） */
            AP_PACKET_CH_STATUS_RSP,    /**< 通道状态返回（下位机 → 上位机） */

            /* ---------------- 通道控制指令 ---------------- */

            AP_PACKET_CAD_REQ,         /**< 扫描指令 */
            AP_PACKET_MONITOR_REQ,      /**< 重点监测指令 */
            AP_PACKET_GUARD_REQ,        /**< 控守指令 */
            AP_PACKET_STOP_REQ,         /**< 停止指令 */

            /* ---------------- 通道结果返回 ---------------- */

            AP_PACKET_CAD_RSP,      /**< 扫描结果返回 */
            AP_PACKET_MONITOR_RSP,   /**< 重点监测结果返回 */
            AP_PACKET_GUARD_RSP,     /**< 控守结果返回 */
            AP_PACKET_STOP_RSP,      /**< 停止结果返回（成功/失败） */

            /* ---------------- ETH ---------------- */
            AP_PACKET_SET_ETH_REQ,       /**< 请求设置ETH配置 */
            AP_PACKET_SET_ETH_RSP,       /**< ETH配置设置结果返回 */

            AP_PACKET_ETH_INFO_REQ,      /**< 请求获取ETH配置 */
            AP_PACKET_ETH_INFO_RSP,      /**< ETH配置返回信息 */

            /* ---------------- OTA ---------------- */
            AP_PACKET_OTA_HEADER_REQ,    /**< 请求OTA升级头信息 */
            AP_PACKET_OTA_HEADER_RSP,    /**< OTA升级头信息返回 */

            AP_PACKET_OTA_PACKET_REQ,    /**< 请求OTA升级数据包 */
            AP_PACKET_OTA_PACKET_RSP,    /**< OTA升级数据包返回 */

            /* ---------------- Reset ---------------- */
            AP_PACKET_REQ_RESET_REQ,          /**< 重启单片机 */
            AP_PACKET_REQ_RESET_RSP,          /**< 重启单片机 */

            /* ---------------- 其他 ---------------- */
            AP_PACKET_REQ_ACK,          /**< ACK / TASK返回 */
            AP_PACKET_LOG,              /**< 日志 / 调试信息数据包 */
            AP_PACKET_TASK_FINISHED,    /**< 任务完成 */
            AP_PACKET_UNKNOWN = 0xFF,          /**< 未知或非法数据包类型 */

} ap_lora_packet_type_t;
typedef struct
{
    uint16_t         MagicNumber;      /**< 数据来源标识（魔术字），用于 区分数据来源<单片机 0x5678 or上位机0x1234>*/
    uint16_t         Length;           /**< 整个packet数据长度 */
    ap_lora_packet_type_t PacketType;       /**< 数据包类型：send rev ota log/ 其他类型 */
} AP_HEADER;
uint32_t crc32(const uint8_t *data, uint32_t len);
#endif //LORACOPY_LORASTRUCT_H