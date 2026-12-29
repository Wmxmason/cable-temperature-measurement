#ifndef RF_SLOT_ENGINE_H
#define RF_SLOT_ENGINE_H

#include <stdbool.h>
#include <stdint.h>

/*
 * CC1310 双 PHY（50 kbps 2-GFSK <-> 5 kbps SimpleLink Long Range）时隙引擎：
 * 基于 TI-RTOS RFCC26XX_multiMode 原生双 RF_Handle 统一独占射频核（2/2 客户端），
 * 严禁与 rf_link_init() 在同一固件中并发初始化。
 */

/* 基础射频与物理层常量。 */
#define RF_SLOT_CHANNEL_COUNT           4U                                     /* 0:433.20 1:433.60 2:434.00 3:434.40 MHz */
#define RF_SLOT_MAX_PAYLOAD             100U                                   /* 覆盖 V3.0 最大载荷 91 B */
#define RF_SLOT_RAT_TICKS_PER_MS        4000U                                  /* 4 MHz RAT：4000 ticks/ms */
#define RF_SLOT_LONG_PREAMBLE_MS        8U                                     /* AREA_BCN 长前导时长（ms） */
#define RF_SLOT_MAX_PREAMBLE_MS         200U                                   /* 扩展前导时长上限（ms） */

/* 超帧与微时隙时长（4 MHz RAT ticks）。 */
#define RF_SLOT_SUPERFRAME_TICKS        4000000UL                              /* 1000.00 ms 超帧 */
#define RF_SLOT_W_LOCAL_TICKS           360000UL                               /* 90.00 ms 区内窗口 */
#define RF_SLOT_MICROSLOT_TICKS         120000UL                               /* 30.00 ms 链式微时隙 */
#define RF_SLOT_WBYP_TICKS              720000UL                               /* 180.00 ms 旁路 LRM 窗口 */
#define RF_SLOT_T_GUARD_SF_TICKS        40000UL                                /* 10.00 ms 超帧保护带 */

/* 30.00 ms 50 kbps 微时隙相位偏移（相对 slot_start_rat）。 */
#define RF_SLOT_PRE_GUARD_TICKS         11200U                                 /* +2.80 ms 标准发送起点 */
#define RF_SLOT_S1_LBT_START_TICKS      3200U                                  /* +0.80 ms S1 LBT 起点 */
#define RF_SLOT_S1_LBT_DUR_TICKS        8000U                                  /* 2.00 ms S1 LBT 持续时长 */
#define RF_SLOT_S1_LBT_RSSI_THR         ((int8_t)(-95))                        /* -95 dBm S1 LBT 忙门限 */
#define RF_SLOT_S1_LBT_NUM_IDLE         1U                                     /* 连续空闲 RSSI 采样数 */
#define RF_SLOT_S1_LBT_NUM_BUSY         2U                                     /* 连续繁忙 RSSI 采样数 */
#define RF_SLOT_RX_OPEN_TICKS           3200U                                  /* +0.80 ms 上游接收开启 */
#define RF_SLOT_DATA_RX_END_TICKS       76800U                                 /* +19.20 ms 上游接收截止 */
#define RF_SLOT_ACK_RX_TIMEOUT_TICKS    22000U                                 /* 5.50 ms ACK 等待超时 */
#define RF_SLOT_TAIL_MARGIN_GATE_TICKS  20000U                                 /* 5.00 ms H4 尾部余量门禁 */

/* 180.00 ms W_byp 5 kbps SL-LRM 相位偏移（相对 wbyp_start_rat）。 */
#define RF_SLOT_WBYP_TX_OFFSET_TICKS    20000U                                 /* +5.00 ms LRM 发送起点 */
#define RF_SLOT_WBYP_RX_OPEN_TICKS      8000U                                  /* +2.00 ms LRM 接收开启 */
#define RF_SLOT_WBYP_DATA_RX_END_TICKS  500000U                                /* +125.00 ms LRM 接收截止 */
#define RF_SLOT_WBYP_ACK_TIMEOUT_TICKS  180000U                                /* 45.00 ms LRM ACK 超时 */
#define RF_SLOT_WBYP_RTT_GATE_TICKS     620000U                                /* 155.00 ms H4 往返门禁 */

/**
 * @brief 射频物理层模式枚举。
 */
typedef enum
{
    RF_SLOT_PHY_50K = 0U,                                                      /* 50 kbps 2-GFSK */
    RF_SLOT_PHY_LRM = 1U                                                       /* 5 kbps SimpleLink Long Range */
} rf_slot_phy_t;

/**
 * @brief 微时隙发送并等待 ACK 结果状态。
 */
typedef enum
{
    RF_SLOT_TX_ACK_OK = 0U,                                                    /* 发送成功且收到合法 ACK */
    RF_SLOT_TX_NO_ACK = 1U,                                                    /* 发送成功但 ACK 超时未达 */
    RF_SLOT_TX_LBT_BUSY = 2U,                                                  /* S1 LBT 侦听忙中止发射 */
    RF_SLOT_TX_ERR = 3U                                                        /* 参数非法或射频命令异常 */
} rf_slot_tx_status_t;

/**
 * @brief 接收窗口执行结果状态。
 */
typedef enum
{
    RF_SLOT_RX_OK = 0U,                                                        /* 收到有效 CRC 通过帧 */
    RF_SLOT_RX_TIMEOUT = 1U,                                                   /* 接收窗口超时未获有效帧 */
    RF_SLOT_RX_ERR = 2U                                                        /* 参数非法、缓冲不足或异常 */
} rf_slot_rx_status_t;

/**
 * @brief 时隙发送并等待 ACK 诊断结果。
 */
typedef struct
{
    rf_slot_tx_status_t status;                                                /* 本次 TX+ACK 汇总状态 */
    uint8_t ack_len;                                                           /* 收到的 ACK 载荷长度（B） */
    int8_t ack_rssi_dbm;                                                       /* 收到的 ACK RSSI（dBm） */
    uint32_t ack_sfd_rat;                                                      /* ACK 帧 SFD RAT 时间戳 */
    uint32_t slot_done_rat;                                                    /* 操作完成时 RAT 时间戳 */
    int32_t tail_margin_ticks;                                                 /* 距时隙结束有符号余量 */
    uint32_t wbyp_rtt_ticks;                                                   /* W_byp 往返耗时（50k 为 0） */
    uint16_t lbt_cs_status;                                                    /* CMD_PROP_CS 状态码 */
    uint16_t tx_cmd_status;                                                    /* CMD_PROP_TX 状态码 */
    uint16_t rx_cmd_status;                                                    /* CMD_PROP_RX 状态码 */
} rf_slot_tx_result_t;

/**
 * @brief 接收窗口诊断结果。
 */
typedef struct
{
    rf_slot_rx_status_t status;                                                /* 本次接收窗口汇总状态 */
    uint8_t rx_len;                                                            /* 收到的有效载荷长度（B） */
    int8_t rx_rssi_dbm;                                                        /* 接收帧 RSSI（dBm） */
    uint32_t rx_sfd_rat;                                                       /* 接收帧 SFD RAT 时间戳 */
    uint32_t rx_done_rat;                                                      /* 接收结束时 RAT 时间戳 */
    uint16_t rx_cmd_status;                                                    /* CMD_PROP_RX 状态码 */
} rf_slot_rx_result_t;

/**
 * @brief 双 PHY 时隙引擎累计运行统计。
 */
typedef struct
{
    uint32_t phy_switches_50k;                                                 /* 切入 50 kbps PHY 次数 */
    uint32_t phy_switches_lrm;                                                 /* 切入 SL-LRM PHY 次数 */
    uint32_t last_phy_switch_ticks;                                            /* 最近一次切换锁定耗时 */
    uint32_t max_phy_switch_ticks;                                             /* 最大 PHY 切换锁定耗时 */
    uint32_t slot_tx_ok;                                                       /* 50k 微时隙 TX+ACK 成功数 */
    uint32_t slot_tx_no_ack;                                                   /* 50k 微时隙 ACK 超时数 */
    uint32_t slot_tx_lbt_busy;                                                 /* S1 LBT 忙退避次数 */
    uint32_t slot_rx_ok;                                                       /* 有效接收帧累计次数 */
    uint32_t slot_rx_timeout;                                                  /* 接收窗口超时累计次数 */
    uint32_t wbyp_tx_ok;                                                       /* W_byp LRM TX+ACK 成功数 */
    uint32_t wbyp_tx_no_ack;                                                   /* W_byp LRM ACK 超时数 */
    int32_t min_50k_tail_margin_ticks;                                         /* 50k 最小尾部余量（tick） */
    uint32_t max_wbyp_rtt_ticks;                                               /* W_byp 最大往返耗时 */
    uint32_t rf_errors;                                                        /* 射频命令错误累计次数 */
} rf_slot_stats_t;

/**
 * @brief 初始化双 PHY（50 kbps 与 SL-LRM）RF_Handle 及静态接收队列。
 *
 * 幂等接口；若第二个 RF_open 失败，会自动调用 RF_close 回滚第一个句柄。
 *
 * @return true 初始化成功，false 队列定义或任一 RF_open 失败。
 */
bool rf_slot_init(void);

/**
 * @brief 查询双 PHY 时隙引擎是否已完成初始化。
 *
 * @return true 已就绪，false 未初始化。
 */
bool rf_slot_is_initialized(void);

/**
 * @brief 释放当前活动 RF_Handle 电源请求并失效频综锁定缓存。
 */
void rf_slot_yield(void);

/**
 * @brief 读取当前 4 MHz RAT 计数器值。
 *
 * @return 32 位回绕 RAT 时间戳。
 */
uint32_t rf_slot_get_rat_time(void);

/**
 * @brief 查询当前活动或最近成功锁定的物理层模式。
 *
 * @return 当前物理层枚举值（未初始化时默认 RF_SLOT_PHY_50K）。
 */
rf_slot_phy_t rf_slot_active_phy(void);

/**
 * @brief 切换至目标 PHY 与逻辑信道并锁定频率合成器。
 *
 * 若 (phy, ch) 与当前已锁定缓存一致，则跳过 CMD_FS 直接返回 true。
 *
 * @param phy 目标物理层（RF_SLOT_PHY_50K 或 RF_SLOT_PHY_LRM）。
 * @param ch  逻辑信道索引（0 ~ 3）。
 * @return true 频综已锁定，false 参数非法、未初始化或锁定失败。
 */
bool rf_slot_prepare(rf_slot_phy_t phy,
                     uint8_t ch);

/**
 * @brief 执行 30.00 ms 50 kbps 链式微时隙 TX+ACK（可选 S1 2.00 ms LBT）。
 *
 * @param ch             逻辑信道索引（0 ~ 3）。
 * @param slot_start_rat 当前微时隙起点 4 MHz RAT 时间戳。
 * @param use_s1_lbt     true 启用 CMD_PROP_CS -> TX -> RX 三级硬件链。
 * @param tx_payload     待发送载荷指针。
 * @param tx_len         待发送载荷长度（1 ~ RF_SLOT_MAX_PAYLOAD）。
 * @param ack_buf        接收 ACK 载荷缓冲区指针。
 * @param ack_max_len    ACK 缓冲区容量（字节，须大于 0）。
 * @param res            可选诊断结果输出指针，非 NULL 时总写入 status。
 * @return 发送与 ACK 结果状态码。
 */
rf_slot_tx_status_t rf_slot_pipe_tx_ack(uint8_t ch,
                                        uint32_t slot_start_rat,
                                        bool use_s1_lbt,
                                        const uint8_t *tx_payload,
                                        uint8_t tx_len,
                                        uint8_t *ack_buf,
                                        uint8_t ack_max_len,
                                        rf_slot_tx_result_t *res);

/**
 * @brief 执行 30.00 ms 50 kbps 链式微时隙上游接收（+0.80 ~ +19.20 ms）。
 *
 * @param ch             逻辑信道索引（0 ~ 3）。
 * @param slot_start_rat 当前微时隙起点 4 MHz RAT 时间戳。
 * @param rx_buf         接收载荷缓冲区指针。
 * @param rx_max_len     接收缓冲区容量（字节，须大于 0）。
 * @param res            可选诊断结果输出指针，非 NULL 时总写入 status。
 * @return 接收状态码。
 */
rf_slot_rx_status_t rf_slot_pipe_rx_data(uint8_t ch,
                                         uint32_t slot_start_rat,
                                         uint8_t *rx_buf,
                                         uint8_t rx_max_len,
                                         rf_slot_rx_result_t *res);

/**
 * @brief 在已锁定的 50 kbps 信道上立即回发 CHAIN_ACK（免频综重锁）。
 *
 * @param ack_payload ACK 载荷指针。
 * @param ack_len     ACK 载荷长度（1 ~ RF_SLOT_MAX_PAYLOAD）。
 * @param tx_done_rat 可选发送完成 RAT 时间戳输出指针。
 * @return true 发送成功，false 状态不符、参数非法或发射失败。
 */
bool rf_slot_pipe_tx_ack_reply(const uint8_t *ack_payload,
                               uint8_t ack_len,
                               uint32_t *tx_done_rat);

/**
 * @brief 执行 180.00 ms W_byp 5 kbps SL-LRM TX+ACK（+5.00 ms 发，45 ms 等）。
 *
 * @param ch             逻辑信道索引（0 ~ 3）。
 * @param wbyp_start_rat 当前 W_byp 窗口起点 4 MHz RAT 时间戳。
 * @param tx_payload     待发送载荷指针。
 * @param tx_len         待发送载荷长度（1 ~ RF_SLOT_MAX_PAYLOAD）。
 * @param ack_buf        接收 ACK 载荷缓冲区指针。
 * @param ack_max_len    ACK 缓冲区容量（字节，须大于 0）。
 * @param res            可选诊断结果输出指针，非 NULL 时总写入 status。
 * @return 发送与 ACK 结果状态码。
 */
rf_slot_tx_status_t rf_slot_wbyp_tx_ack(uint8_t ch,
                                        uint32_t wbyp_start_rat,
                                        const uint8_t *tx_payload,
                                        uint8_t tx_len,
                                        uint8_t *ack_buf,
                                        uint8_t ack_max_len,
                                        rf_slot_tx_result_t *res);

/**
 * @brief 执行 180.00 ms W_byp 5 kbps SL-LRM 上游接收（+2.00 ~ +125.00 ms）。
 *
 * @param ch             逻辑信道索引（0 ~ 3）。
 * @param wbyp_start_rat 当前 W_byp 窗口起点 4 MHz RAT 时间戳。
 * @param rx_buf         接收载荷缓冲区指针。
 * @param rx_max_len     接收缓冲区容量（字节，须大于 0）。
 * @param res            可选诊断结果输出指针，非 NULL 时总写入 status。
 * @return 接收状态码。
 */
rf_slot_rx_status_t rf_slot_wbyp_rx_data(uint8_t ch,
                                         uint32_t wbyp_start_rat,
                                         uint8_t *rx_buf,
                                         uint8_t rx_max_len,
                                         rf_slot_rx_result_t *res);

/**
 * @brief 在已锁定的 SL-LRM 信道上立即回发旁路 CHAIN_ACK（免频综重锁）。
 *
 * @param ack_payload ACK 载荷指针。
 * @param ack_len     ACK 载荷长度（1 ~ RF_SLOT_MAX_PAYLOAD）。
 * @param tx_done_rat 可选发送完成 RAT 时间戳输出指针。
 * @return true 发送成功，false 状态不符、参数非法或发射失败。
 */
bool rf_slot_wbyp_tx_ack_reply(const uint8_t *ack_payload,
                               uint8_t ack_len,
                               uint32_t *tx_done_rat);

/**
 * @brief 在 W_local 窗口发送 50 kbps 长前导信标（CMD_PROP_TX_ADV）。
 *
 * @param ch          逻辑信道索引（0 ~ 3）。
 * @param start_rat   绝对发送起点 RAT 时间戳（仅 use_abstime 为 true 有效）。
 * @param use_abstime true 使用 TRIG_ABSTIME 定时启动，false 使用 TRIG_NOW。
 * @param payload     待发送信标载荷指针。
 * @param len         信标载荷长度（1 ~ RF_SLOT_MAX_PAYLOAD）。
 * @param preamble_ms 扩展前导时长（1 ~ RF_SLOT_MAX_PREAMBLE_MS）。
 * @return true 发送成功，false 参数非法、未初始化或发射失败。
 */
bool rf_slot_local_send_bcn(uint8_t ch,
                            uint32_t start_rat,
                            bool use_abstime,
                            const uint8_t *payload,
                            uint8_t len,
                            uint16_t preamble_ms);

/**
 * @brief 在 W_local 窗口以绝对截止时刻接收 50 kbps L1/L2 上行帧。
 *
 * @param ch         逻辑信道索引（0 ~ 3）。
 * @param end_rat    接收截止绝对 4 MHz RAT 时间戳。
 * @param rx_buf     接收载荷缓冲区指针。
 * @param rx_max_len 接收缓冲区容量（字节，须大于 0）。
 * @param res        可选诊断结果输出指针，非 NULL 时总写入 status。
 * @return 接收状态码。
 */
rf_slot_rx_status_t rf_slot_local_rx(uint8_t ch,
                                     uint32_t end_rat,
                                     uint8_t *rx_buf,
                                     uint8_t rx_max_len,
                                     rf_slot_rx_result_t *res);

/**
 * @brief 在已锁定的 50 kbps 信道上立即发送 S_ACK 或 JOIN_RSP。
 *
 * @param payload 待发送载荷指针。
 * @param len     载荷长度（1 ~ RF_SLOT_MAX_PAYLOAD）。
 * @return true 发送成功，false 状态不符、参数非法或发射失败。
 */
bool rf_slot_local_tx_now(const uint8_t *payload,
                          uint8_t len);

/**
 * @brief 获取时隙引擎运行统计快照。
 *
 * @param stats 输出统计结构体指针，为 NULL 时忽略。
 */
void rf_slot_get_stats(rf_slot_stats_t *stats);

/**
 * @brief 清零统计计数器并将 min_50k_tail_margin_ticks 复位为 INT32_MAX。
 */
void rf_slot_reset_stats(void);

#endif                                                                         /* RF_SLOT_ENGINE_H */
