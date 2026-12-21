//
// Created by 114514 on 2026/11/10.
//

#ifndef LORACOPY_LORASTRUCT_H
#define LORACOPY_LORASTRUCT_H
#include "stm32f4xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
/* 仅用于 LR1121 的 IRQ/开关等常量(纯枚举定义,不引入驱动实现) */
#include "lr11xx_system_types.h"

typedef struct __SPI_HandleTypeDef SPI_HandleTypeDef;
typedef struct {
    GPIO_TypeDef *Gpio; //GPIO端口
    uint16_t pin;  //Pin引脚
}GpioPin;

/* ============================ 芯片类型 ============================ */
typedef enum {
    LORA_CHIP_SX1262 = 0,   /**< Semtech SX1262 */
    LORA_CHIP_LLCC68,       /**< Semtech LLCC68  */
    LORA_CHIP_LR1121        /**< Semtech LR1121  */
} lora_chip_t;

/* ============================ 芯片固定参数(不随扫描表变化) ============================
 * 这些值对所有芯片一致,由 LoraManager 在实例初始化时灌入 inst->pkt/rf/cad。 */
#define LORA_SYNC_WORD           0x3444   /**< SX1262/LLCC68:LoRa 公网同步字(16bit 寄存器编码) */
#define LORA_PREAMBLE_SYMBOLS    8        /**< 前导码 8 个符号 */
#define LORA_CAD_DET_PEAK        45       /**< CAD 检出峰值(5bit 整数 + 3bit 1/8);24 过低导致 LR1121 每个频点误检,暂按 MCU0 优化表取 45 */
#define LORA_CAD_DET_MIN         10       /**< CAD 最小检出值 */

/* ============================ LR1121 专属常量 ============================
 * LR1121 走 Semtech 官方 lr11xx 驱动,和 SX1262/LLCC68 的 LibDriver 表示方式不同:
 *   - 同步字只有 8bit(公网 0x34 / 私有 0x12),而 LibDriver 是 16bit(0x3444/0x1424);
 *   - 发射功率上限按 HPA 给到 +22dBm(硬件相关,与 MCU0 对齐);
 *   - 连续接收用 RTC step 表示,0xFFFFFF = 永不超时。 */
#define LORA_LR1121_SYNC_WORD       0x34        /**< LoRa 公网同步字(8bit,16bit 形式为 0x3444) */
#define LORA_LR1121_TX_DBM_MAX      22          /**< 发射功率上限(+22dBm,HPA) */
#define LORA_LR1121_PA_HP_DBM_MIN   15          /**< ≥15dBm 走 HPA(VBAT),否则 LPA(VREG) */
#define LORA_LR1121_PAYLOAD_MAX     255         /**< 单包负载上限 */
#define LORA_LR1121_RX_CONTINUOUS   0xFFFFFFUL  /**< 连续接收:RTC step 无限 */
#define LORA_LR1121_TCXO_TICKS      300         /**< TCXO 起振等待:30.52us × 300 ≈ 9.2ms */

/* DIO1 中断掩码:与 MCU0 的 LR1121_IRQ_MASK 一致(终止类事件 + CAD 事件 + 前导/同步字) */
#define LORA_LR1121_DIO1_MASK   (LR11XX_SYSTEM_IRQ_TX_DONE | LR11XX_SYSTEM_IRQ_RX_DONE | \
                                 LR11XX_SYSTEM_IRQ_TIMEOUT | LR11XX_SYSTEM_IRQ_HEADER_ERROR | \
                                 LR11XX_SYSTEM_IRQ_CRC_ERROR | LR11XX_SYSTEM_IRQ_CAD_DONE | \
                                 LR11XX_SYSTEM_IRQ_CAD_DETECTED | LR11XX_SYSTEM_IRQ_PREAMBLE_DETECTED | \
                                 LR11XX_SYSTEM_IRQ_SYNC_WORD_HEADER_VALID)

/* ============================ 中性枚举（与具体库解耦） ============================ */
/* SF 取值范围按芯片/带宽受限:
 *   SX1262/SX1268 : SF5..SF12(各带宽)
 *   LLCC68        : BW125 -> SF5..SF9
 *                   BW250 -> SF5..SF10
 *                   BW500 -> SF5..SF11
 * 具体校验见 LoraManager.c 的 lora_sf_max_for()。 */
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
    LORA_PHASE_IDLE = 0, LORA_PHASE_SCAN, LORA_PHASE_MONITOR, LORA_PHASE_GUARD,
    LORA_PHASE_TX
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
#include "lora_if_ctx.h"

typedef struct _LoraInstance LoraInstance;
typedef struct _ap_lora_runtime ap_lora_runtime_t;
typedef struct _lora_ops lora_ops_t;

/* ============================ 芯片操作函数表(多态) ============================
 * 每种芯片一张静态 const 表,实例初始化时绑定一次;之后公共层只认 inst->ops,
 * 不再 switch(inst->chip)。签名统一为强类型 LoraInstance*。 */
struct _lora_ops {
    uint8_t (*bind)(LoraInstance *inst, void *handle);
    uint8_t (*radio_config)(LoraInstance *inst);
    uint8_t (*apply_config)(LoraInstance *inst);
    uint8_t (*start_cad)(LoraInstance *inst);
    uint8_t (*start_rx)(LoraInstance *inst);
    uint8_t (*send)(LoraInstance *inst, const uint8_t *buf, uint16_t len);
    uint8_t (*irq_handler)(LoraInstance *inst);
    uint8_t (*set_idle)(LoraInstance *inst);
    int16_t (*get_rssi)(LoraInstance *inst);
    int8_t  (*get_snr)(LoraInstance *inst);
};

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
    lora_ldro_t    ldro;      /**< 低速优化(SF11/12 @ 125k 自动开) */
    lora_crc_t     crc;
    lora_header_t  header;    /**< 显式/隐式头(固定显式) */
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
/* 4 颗芯片各一张结果表(3×SX1262 + 1×LR1121)。
 * 单表 1024 项 × 12B ≈ 12KB,四张 ≈ 48KB,与原来两张 2048 项占用持平。 */
#define LORA_DYN_MAX_ITEMS  1024/**< 动态展开总条目上限（idx 反推越界保护） */

#pragma pack(push, 1)
typedef struct {
    uint8_t  bw;         /**< 带宽 lora_bw_t */
    uint8_t  n_sf;       /**< 组内 SF 个数（裁剪后） */
    uint8_t  sf[8];      /**< SF 集合（裁剪后有效项） */
    uint32_t freq_step;  /**< 本组扫频步进 Hz（0 = 回退到全局 freq_step） */
} lora_scan_bw_group_t;  /* 定长 14B */
#pragma pack(pop)

/* 定长(79字节)：上位机 CAD_REQ 直接 memcpy 下发，MCU 解析同款结构
 * 注：CAD 四项参数（符号数/检出峰值/最小检出/超时）已升级为芯片级配置，
 * 由独立的 CAD_CFG_REQ 命令下发到所选芯片，SCAN/MONITOR/GUARD 全部沿用，
 * 因此这里不再内嵌。 */
#pragma pack(push, 1)
typedef struct {
    uint32_t freq_start;        /**< 起始频率 Hz */
    uint32_t freq_stop;         /**< 终止频率 Hz */
    uint32_t freq_step;         /**< CAD 步进 Hz（频率最内层间距） */
    uint16_t exec_times;        /**< CAD 执行次数 = 全表遍历轮数上限（0=无限，仅控守用） */
    uint8_t  n_group;           /**< 带宽分组数（≤LORA_DYN_MAX_GROUP） */
    lora_scan_bw_group_t group[LORA_DYN_MAX_GROUP];
    /* 派生量（上位机填 0，MCU 侧解析后重算；保持定长不变） */
    uint32_t n_freq;            /**< 频率点数（派生量：各组中最大的频点数） */
    uint16_t group_total_sf;    /**< Σ 各分组 n_sf（每频点的组合数） */
    uint16_t total;             /**< 一轮总数 = Σ(各组 n_sf × 组频点数) */
} lora_scan_config_t;
#pragma pack(pop)

/* ============================ 上位机定长通信结构(与 TCP 帧对齐) ============================
 * 原则:全部 pack(1) 定长,不做动态解析;上位机按同款结构 memcpy 组包。
 * 三组命令完全独立、互不依赖:
 *   CAD_CFG_REQ : 所选芯片的 CAD 参数配置(SCAN/MONITOR/GUARD 全部沿用)
 *   CAD_REQ     : SCAN 动态扫描(仅动态参数,不内嵌任何 CAD 参数)
 *   MONITOR/GUARD_REQ : 单点固定参数循环(完整参数直接下发,不依赖 lock_idx/动态表) */

/* CAD 参数配置载荷(8字节定长):CAD_CFG_REQ 使用
 * 芯片级配置:作用于所选芯片的全部后续 CAD 任务(SCAN/MONITOR/GUARD 共用) */
#pragma pack(push, 1)
typedef struct {
    uint8_t  chip;          /* 目标芯片号:0=SX1262 1=LLCC68 */
    uint8_t  cad_symb_nb;   /* CAD 符号数(lora_cad_sym_t) */
    uint8_t  cad_det_peak;  /* CAD 检出峰值 */
    uint8_t  cad_det_min;   /* CAD 最小检出值 */
    uint32_t cad_timeout;   /* CAD 超时 ms */
} lora_ap_cad_cfg_req_t;     /* 定长 8B */
#pragma pack(pop)

/* SCAN 载荷(80字节定长):CAD_REQ 使用,chip 放首位。
 * cfg 只含频率范围/步进 + BW/SF 分组 + exec_times,不含任何 CAD 参数。 */
#pragma pack(push, 1)
typedef struct {
    uint8_t            chip;   /* 目标芯片号:0=SX1262 1=LLCC68 */
    lora_scan_config_t cfg;    /* 79B:SCAN 动态参数 */
} lora_ap_cad_req_t;           /* 定长 80B */
#pragma pack(pop)

/* MONITOR/GUARD 共用载荷(17字节定长):MONITOR_REQ / GUARD_REQ 使用
 * 上位机直接下发完整单点参数,MCU 不查动态表、不依赖任何 idx。 */
#pragma pack(push, 1)
typedef struct {
    uint8_t  chip;        /* 目标芯片号:0=SX1262 1=LLCC68 */
    uint32_t freq_hz;     /* 单点频率 Hz */
    uint8_t  sf;          /* 扩频因子 SF5~SF12 */
    uint8_t  bw;          /* 带宽 125/250/500K */
    uint8_t  cr;          /* 编码率 4/5~4/8 */
    uint8_t  ldro;        /* 低速优化 0/1 */
    uint8_t  header;      /* 显式/隐式头 0=显式 1=隐式 */
    uint8_t  iq;          /* IQ 极性 0=正常 1=翻转 */
    uint16_t sync_word;   /* 同步字 */
    uint8_t  crc;         /* CRC 开关 0/1 */
    uint8_t  pkt_len;     /* 包长(载荷长度) */
    uint16_t exec_times;  /* 执行次数:MONITOR 必>0;GUARD 0=无限,>0=有限轮 */
} lora_ap_mg_req_t;       /* 定长 17B */
#pragma pack(pop)

/* 停止载荷(1字节定长):STOP_REQ 带目标芯片号 */
typedef struct {
    uint8_t chip;            /* 停止目标芯片号:0=SX1262 1=LLCC68 */
} lora_ap_stop_req_t;           /* 定长 1B */

/* 载荷定长上限(与 rx_active_buf/上位机定长对齐):255 = LoRa 单包载荷硬上限,
 * TX_REQ/HIT 帧与两处 runtime 缓冲统一按此定长 */
#define LORA_TX_PAYLOAD_MAX 255

/* ============================ TX 命令载荷(与 TCP 帧对齐) ============================
 * TX_REQ:上位机下发发射参数+数据,MCU 收到后默认持续发送直到 TX_STOP_REQ。
 * chip 放首位:ApDispatch 按它解析目标实例,不写死芯片。 */

/* TX 发送载荷(271字节定长):TX_REQ 使用 */
#pragma pack(push, 1)
typedef struct {
    uint8_t  chip;          /* 目标芯片号:0=SX1262 1=LLCC68 */
    uint32_t freq_hz;       /* 发射频率 Hz */
    uint8_t  sf;            /* 扩频因子 SF5~SF12 */
    uint8_t  bw;            /* 带宽 125/250/500K */
    uint8_t  cr;            /* 编码率 4/5~4/8 */
    uint8_t  ldro;          /* 低速优化 0/1 */
    uint8_t  crc;           /* CRC 开关 0/1 */
    uint8_t  header;        /* 显式/隐式头 0=显式 1=隐式 */
    uint8_t  iq;            /* IQ 极性 0=正常 1=翻转 */
    int8_t   tx_dbm;        /* 发射功率 dBm */
    uint16_t interval_ms;   /* 发送间隔 ms(0=用默认 200ms) */
    uint8_t  payload_len;   /* 实际数据长度 */
    uint8_t  payload[LORA_TX_PAYLOAD_MAX]; /* 发送数据(定长) */
} lora_ap_tx_req_t;           /* 定长 271B */
#pragma pack(pop)

/* TX 命令应答/停止结果(13字节定长):TX_RSP / TX_STOP_RSP 携带
 * 注:pack(1) 下无对齐填充,实际 sizeof=13,上位机按同结构组包即可 */
#pragma pack(push, 1)
typedef struct {
    uint8_t  chip;         /* 目标芯片号:0=SX1262 1=LLCC68 */
    uint8_t  kind;         /* 0=命令应答 */
    uint8_t  result;       /* 0=ACCEPT 1=REJECT(err_code 说明原因) */
    uint8_t  running;      /* 1=发送中 0=已停止 */
    uint8_t  err_code;     /* 拒绝原因:0=无 3=参数非法 6=无效芯片号(ap_result_kind_t) */
    uint32_t tx_total;     /* 累计已发总包数(停止回包=快照) */
    uint32_t tick_ms;      /* 快照时刻 ms */
} lora_ap_tx_stat_t;       /* 定长 13B */
#pragma pack(pop)

/* 统计快照(30字节定长):命令应答结果 + 当前状态机统计,STOP_RSP 等携带
 * chip 放首位:上位机据此区分是哪个芯片的快照。 */
#pragma pack(push, 1)
typedef struct {
    uint8_t  chip;         /* 所属芯片号:0=SX1262 1=LLCC68 */
    uint8_t  kind;         /* 帧类:0=命令应答 1=模式结束汇总 */
    uint8_t  result;       /* 应答结果:0=ACCEPT 1=REJECT(err_code 说明原因) */
    uint8_t  phase;        /* 当前/终止阶段:0=IDLE 1=SCAN 2=MONITOR 3=GUARD 4=TX */
    uint8_t  running;      /* 应答后状态机是否运行(1=运行中) */
    uint8_t  err_code;     /* 拒绝原因:0=无 3=参数非法 6=无效芯片号 7=芯片卡死(ap_result_kind_t) */
    uint32_t table_len;    /* 展开总条目(每轮) */
    uint32_t round_cnt;    /* 当前累计轮数 */
    uint32_t round_limit;  /* 轮数上限(0=无限轮) */
    uint32_t hits;         /* 当前任务累计 RX 成功次数 */
    uint32_t cur_idx;      /* 当前游标(SCAN)或锁定项(MONITOR/GUARD) */
    uint32_t tick_ms;      /* 快照时刻 ms */
} lora_ap_stat_t;          /* 定长 30B */
#pragma pack(pop)

/* 通道状态返回(定长 121B):CH_STATUS_RSP 携带,整板全芯片状态一次拉取
 * 结构:1B channel_count + 4 个 stat 快照(固定 4 槽位,与"原 4 通道"对齐)
 * 空槽/未挂载芯片:chip=0 表示无芯片,上位机按 channel_count 与 ch[].chip 过滤。 */
#pragma pack(push, 1)
typedef struct {
    uint8_t channel_count;      /* 本板实际通道/芯片数(huang:4 / dev:2) */
    lora_ap_stat_t ch[4];       /* 每通道快照:chip 字段区分芯片(huang:0=LR1121 1/2/3=SX1262;dev:1=SX1262 5=LLCC68) */
} lora_ap_ch_status_t;         /* 定长 1+4*30=121B */
#pragma pack(pop)

/* 命中上报(26字节定长):只报告命中,CAD/MONITOR/GUARD 三个 RSP 共用
 * chip 放首位:上位机据此区分命中来自哪个芯片。 */
#pragma pack(push, 1)
typedef struct {
    uint8_t  chip;         /* 所属芯片号:0=SX1262 1=LLCC68 */
    uint8_t  kind;         /* 帧类:1=RX 成功命中 2=CAD 命中但 RX 超时(无帧) */
    uint8_t  phase;        /* 来源阶段:1=SCAN 2=MONITOR 3=GUARD */
    uint16_t idx;          /* 命中项序号(全表 idx) */
    uint32_t freq_hz;      /* 命中频点 */
    uint8_t  sf;           /* 命中扩频因子 */
    uint8_t  bw;           /* 命中带宽 */
    uint8_t  cr;           /* 编码率(固定 4/6) */
    uint8_t  ldro;         /* 低速优化(SF11/12@125k=1) */
    uint8_t  crc;          /* CRC 开关(固定开) */
    uint8_t  header;       /* 显式/隐式头(固定显式) */
    uint8_t  iq;           /* IQ 极性(固定正常) */
    int16_t  rssi;         /* CAD 检出 RSSI(dBm) */
    int8_t   snr;          /* RX 确认窗 SNR(dB) */
    uint8_t  frame_cnt;    /* 该命中项累计确认帧数 */
    uint32_t last_seen_ms; /* 最近命中时刻 ms */
    uint16_t round_cnt;    /* 当前任务累计 RX 成功次数(每收到一帧 +1,非轮数) */

    /* ===== P0#4 扩展:原始负载 + tag(irq 标志位图) ===== */
    uint16_t tag;          /* 本次 RX 事件位图原样透传(与芯片 IRQ 位义一致):
                            *   RX_DONE/CRC_ERR/HEADER_ERR/TIMEOUT/CAD_DETECTED... */
    uint8_t  data_len;     /* 原始负载字节数(≤LORA_TX_PAYLOAD_MAX);kind=2 未解出帧时为 0 */
    uint8_t  data[LORA_TX_PAYLOAD_MAX]; /* 原始负载(定长, 未满补 0) */
} lora_ap_hit_t;           /* 定长 26+2+1+255=284B */
#pragma pack(pop)

/* ============================ 运行时（与实例双向指针互指，1:1） ============================ */
/* runtime 只承载"业务状态机 + 数据"(phase/radio/running/扫描表与结果)，
 * 硬件动作(写参数/发 CAD/读 RSSI)一律直接调 LoraDevice 的 lora_* 系列,
 * 多态已由 inst->ops 函数表完成,这里只放业务状态,不放函数指针。 */
struct _ap_lora_runtime {
    LoraInstance *inst;         /**< 反向指回芯片实例 */

    lora_radio_t radio;         /**< 业务层认为芯片当前所在模式(CAD/RX/IDLE) */
    lora_phase_t phase;         /**< 业务阶段 */
    uint8_t      running;
    /**< 当前任务发起命令的请求序号:启动命令(CAD/MONITOR/GUARD/TX)受理时绑定;
     *  任务结束异步上报(TASK_FINISHED / TX超时 TX_STOP_RSP)报文回带,
     *  供上位机把"任务完成"对账到原始发起命令。 */
    uint16_t     req_seq;

    /* --- RX 接收成果(回调/IRQ 任务写入,业务任务读取)——运行态,随 runtime 走 --- */
    uint16_t rx_len;                           /**< 本次接收长度 */
    uint8_t  rx_active_buf[LORA_TX_PAYLOAD_MAX]; /**< 成果缓冲:回调写入,业务任务读取 */
    uint8_t  rx_valid;                         /**< 收到合法包标志 */
    uint16_t irq_status;                       /**< 本次 DIO1 中断触发的事件位(回调累计,动作层消费) */

    const lora_scan_item_t *scan_table;    /**< 【兼容字段】静态扫描表(未用,动态配置后恒为 NULL) */
    lora_scan_config_t      dyn_cfg;       /**< 动态扫描配置(上位机下发,状态机唯一数据源) */
    uint16_t               n_freq_group[LORA_DYN_MAX_GROUP];
    /**< 每带宽分组的频点数(finalize 按组步进算出;idx 反推用,不进 wire 结构) */
    lora_scan_result_t     *scan_result;   /**< 扫描结果表(按 LORA_DYN_MAX_ITEMS 预留) */
    uint16_t               table_len;      /**< 当前任务总条目 = dyn_cfg.total(SCAN 载入后同步) */
    uint16_t               table_idx;      /**< SCAN 推进游标 */
    lora_scan_item_t       tgt_item;       /**< MONITOR/GUARD 固定单点项(上位机完整参数下发,不经动态表) */
    lora_scan_result_t     tgt_res;        /**< MONITOR/GUARD 单点结果槽(不经扫描表,独立记录命中统计) */
    uint16_t               round_cnt;      /**< 当前累计轮数(MONITOR/GUARD 用) */
    uint16_t               round_limit;    /**< 轮数上限:MONITOR 有限值,GUARD=0 表示无限 */
    uint32_t               round_hits;     /**< 当前任务累计 RX 成功次数(每收一帧 +1;快照 hits 数据源) */
    uint32_t               rx_timeout_ms;  /**< RX 确认窗软超时(ms):防假阳性后 RX 挂死 */

    uint16_t cal_freq_lo_mhz;
    uint16_t cal_freq_hi_mhz;

    /* --- TX 持续发送数据(runtime 承载发送包,spy 信源引擎照此发包) --- */
    uint8_t  tx_payload[LORA_TX_PAYLOAD_MAX];  /* 发送数据 */
    uint8_t  tx_payload_len;
    uint16_t tx_interval_ms;                   /* 发送间隔(0=用默认 200ms) */
    uint32_t tx_total;                         /* 本芯片累计已发总包数 */
    uint32_t tx_sent_ms;                       /* 上一包 SetTx 的时刻(用于 TX 超时判别) */
    uint32_t last_fire_ms;                     /**< 最近一次下发 CAD/RX 的时刻(软超时窗口起点) */
};

/* ============================ 芯片实例 ============================ */
struct _LoraInstance {
    lora_if_ctx_t ctx;          /**< 驱动上下文槽位(必须恒为第一个成员:&inst->ctx == inst,
                                 *  库经 ctx->drv 取 handle,interface 经强转回 inst 取 hw) */
    lora_chip_t chip;           /**< 芯片类型 */
    uint8_t     id;             /**< 逻辑芯片号(上位机 cmd.chip 用的编号 0..3) */
    LoraHw      hw;             /**< 硬件引脚 */

    LoraModParams mod;          /**< 调制参数 */
    LoraPktParams pkt;          /**< 帧参数 */
    LoraCadParams cad;          /**< CAD 参数 */
    LoraRfParams  rf;           /**< 射频参数 */

    volatile uint8_t    ready;    /**< 1=芯片初始化完成;IRQ 任务据此丢弃复位/上电毛刺中断 */
    ap_lora_runtime_t  *rt;       /**< 专属运行时（1:1） */
    TaskHandle_t        task;     /**< 本实例的芯片专属业务任务(RX/扫描 + TX 发送),不是中断标记任务 */
    TaskHandle_t        rx_task;  /**< 本实例的接收任务(DIO1 读数据),ISR 按此通知 */

    void (*callBack)(uint16_t type, uint8_t *buf, uint16_t len);   /* 驱动 IRQ 事件回调 */
    const lora_ops_t *ops;    /**< 芯片操作函数表(bind 时按 chip 填一次,之后不变) */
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

            AP_PACKET_CAD_REQ,         /**< 扫描指令(SCAN 动态参数) */
            AP_PACKET_MONITOR_REQ,      /**< 重点监测指令(完整单点参数) */
            AP_PACKET_GUARD_REQ,        /**< 控守指令(完整单点参数) */
            AP_PACKET_STOP_REQ,         /**< 停止指令(带目标芯片号) */

            /* ---------------- CAD 芯片级参数配置 ---------------- */

            AP_PACKET_CAD_CFG_REQ,  /**< CAD 参数配置(作用于所选芯片的全部 CAD 任务) */
            AP_PACKET_CAD_CFG_RSP,   /**< CAD 参数配置结果返回 */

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

            /* ---------------- 发射控制(TX 持续发送) ---------------- */
            AP_PACKET_TX_REQ,           /**< 启动持续发送(上位机→MCU, 携带参数+数据) */
            AP_PACKET_TX_RSP,           /**< 启动发送应答(MCU→上位机, 携带 TX 快照) */
            AP_PACKET_TX_STOP_REQ,      /**< 停止持续发送(上位机→MCU, 携带目标芯片号) */
            AP_PACKET_TX_STOP_RSP,      /**< 停止发送应答(MCU→上位机, 携带 TX 快照) */
            AP_PACKET_UNKNOWN = 0xFF,          /**< 未知或非法数据包类型 */

} ap_lora_packet_type_t;
typedef struct
{
    uint16_t         MagicNumber;      /**< 数据来源标识（魔术字），用于 区分数据来源<单片机 0x5678 or上位机0x1234>*/
    uint16_t         Length;           /**< 整个packet数据长度 */
    ap_lora_packet_type_t PacketType;       /**< 数据包类型：send rev ota log/ 其他类型
                                         * 线位约定:仅低 1 字节有效;高字节(偏移5-6)复用为
                                         * 请求序号 seq(uint16,小端),上位机组包:
                                         *   PacketType = type | (seq << 8)
                                         * MCU 对 REQ 即时应答回显 seq,任务完成上报回带 req_seq,
                                         * 持续上报(命中/日志)恒 0。 */
} AP_HEADER;

/* ============================ 统一上报结果头 AP_RESULT ============================
 * Head 与 payload 分离: AP_HEADER(8B) + AP_RESULT(3B) + payload
 * success  : 本次操作是否成功, 0=失败, 1=成功（严格二值）
 * mcu0     : MCU 标识, 当前恒为 0
 * errorCode: 本次操作的错误/结果码(见 ap_result_kind_t)
 *
 * 注意: 只用于 MCU → 上位机的上报/应答方向；上位机下发的命令帧不带 AP_RESULT。
 * payload 长度 = AP_HEADER.Length - sizeof(AP_HEADER) - sizeof(ap_result_t)。
 * 失败时同样可带 payload（错误上下文），App 必须先判 success 再解析 payload。
 */
typedef enum {
    AP_KIND_OK            = 0,   /**< 一般成功 */
    AP_KIND_RX_HIT        = 1,   /**< RX 成功命中 */
    AP_KIND_TIMEOUT       = 2,   /**< 超时：CAD 命中但 RX 无帧 */
    AP_KIND_INVALID_PARAM = 3,   /**< 参数非法 */
    AP_KIND_CRC_ERROR     = 4,   /**< CRC / 校验失败 */
    AP_KIND_FLASH_FAIL    = 5,   /**< 写 Flash 失败 */
    AP_KIND_INVALID_CHIP  = 6,   /**< 无效芯片号 */
    AP_KIND_CHIP_STUCK    = 7,   /**< 芯片卡死 */
    AP_KIND_QUEUE_FULL    = 8,   /**< 上报队列满 */
    AP_KIND_NOT_SUPPORTED = 9,   /**< 未实现 / 不支持 */
    AP_KIND_ERROR         = 10,  /**< 通用失败(带错误上下文 payload) */
} ap_result_kind_t;

typedef enum {
    AP_RESULT_FAILURE = 0,
    AP_RESULT_SUCCESS = 1,
} ap_result_success_t;

#pragma pack(push, 1)
typedef struct {
    uint8_t success;    /**< 本次操作是否成功: 0=失败 1=成功 */
    uint8_t mcu0;       /**< MCU 标识, 当前恒为 0 */
    uint8_t errorCode;  /**< 本次操作错误/结果码, 见 ap_result_kind_t */
} ap_result_t;                     /**< 固定 3B */
#pragma pack(pop)

#pragma pack(push, 1)
typedef struct {
    char fw_version[32];
    uint8_t mcu_id;
    LoraEthHeader eth_config;
}lora_device_info_t;
#pragma pack(pop)

/* DEV_INFO_RSP / ETH_INFO_RSP 的 payload 就是纯业务数据本身(lora_device_info_t /
 * LoraEthHeader),不再包裹任何 stat/结果头 —— 本次操作状态由 AP_RESULT Head(3B) 独立承担。
 */

uint8_t lora_device_info_get(lora_device_info_t *out);

uint32_t crc32(const uint8_t *data, uint32_t len);
#endif //LORACOPY_LORASTRUCT_H