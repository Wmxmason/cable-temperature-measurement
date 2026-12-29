#ifndef RF_LINK_H
#define RF_LINK_H

#include <stdbool.h>
#include <stdint.h>

#define RF_LINK_CHANNEL_COUNT           4U                                     /* 0:433.20, 1:433.60, 2:434.00, 3:434.40 MHz */
#define RF_LINK_MAX_PAYLOAD             100U                                   /* 覆盖 V3.0 91 B AGG_DATA 最大载荷 */
#define RF_LINK_RAT_TICKS_PER_MS        4000U                                  /* 4 MHz RAT: 4000 ticks/ms */
#define RF_LINK_LONG_PREAMBLE_MS        8U                                     /* AREA_BCN 8.00 ms 扩展前导 */
#define RF_LINK_MAX_PREAMBLE_MS         200U                                   /* 扩展前导时长上限（ms） */
#define RF_LINK_SNIFF_RSSI_THR_DEFAULT  ((int8_t)(-105))                       /* 默认嗅探 RSSI 门限（dBm） */

typedef struct
{
    uint32_t total_steps;                                                      /* 累计嗅探步进次数 */
    uint32_t done_ok;                                                          /* 成功接收帧次数（含 ENDED 有效帧） */
    uint32_t done_idle;                                                        /* PROP_DONE_IDLE 退出次数 */
    uint32_t done_idle_timeout;                                                /* PROP_DONE_IDLETIMEOUT 退出次数 */
    uint32_t done_rx_timeout;                                                  /* PROP_DONE_RXTIMEOUT 退出次数 */
    uint32_t done_ended_empty;                                                 /* PROP_DONE_ENDED 且无有效帧次数 */
    uint32_t done_err;                                                         /* 其他错误状态或帧提取失败次数 */
    uint16_t last_status;                                                      /* 最后一步 RF 命令状态码 */
} rf_link_sniff_stats_t;

/**
 * @brief 初始化射频驱动并配置接收数据队列
 *
 * 全部缓冲与对象采用静态分配，调用前须先完成 Board_init()，由单个任务独占持有。
 *
 * @return true 初始化成功，false 队列初始化或 RF_open() 失败
 */
bool rf_link_init(void);

/**
 * @brief 查询射频驱动是否已完成初始化
 *
 * @return true 射频驱动已就绪，false 尚未初始化或初始化失败
 */
bool rf_link_is_initialized(void);

/**
 * @brief 释放射频电源请求，允许 CC1310 进入 Standby 低功耗模式
 *
 * 通过调用 RF_yield() 通知射频驱动当前无后续命令，可在任务空闲时断电降耗；
 * 若射频驱动尚未初始化，则直接返回不做任何操作。
 */
void rf_link_yield(void);

/**
 * @brief 切换射频工作频点并锁定频率合成器
 *
 * @param ch 逻辑信道编号，范围 0 ~ (RF_LINK_CHANNEL_COUNT - 1)
 * @return true 频综锁定成功，false 未初始化、信道越界或锁定失败
 */
bool rf_link_set_channel(uint8_t ch);

/**
 * @brief 阻塞发送一帧射频有效载荷
 *
 * @param payload 待发送数据缓冲区指针，不可为 NULL
 * @param len     待发送字节数，范围 1 ~ RF_LINK_MAX_PAYLOAD
 * @return true 发送完成且状态正常，false 未初始化、参数非法或发射失败
 */
bool rf_link_send(const uint8_t *payload,
                  uint8_t len);

/**
 * @brief 读取当前 4 MHz RAT（Radio Timer）计数器值
 *
 * 射频核激活时直接读取硬件 RAT；射频休眠时由 TI RF 驱动基于 AON RTC 同步换算。
 *
 * @return 当前 4 MHz RAT 计数器值（32 位回绕）
 */
uint32_t rf_link_get_rat_time(void);

/**
 * @brief 在指定超时时间内阻塞接收一帧合法射频数据包
 *
 * 射频核自动丢弃 CRC 错误帧，直到收到有效帧或超时返回。
 *
 * @param buf        接收有效载荷的输出缓冲区指针，不可为 NULL
 * @param max_len    输出缓冲区最大容量（字节），须大于 0
 * @param timeout_ms 接收超时时间（毫秒），范围 1 ~ 500000
 * @param rssi_dbm   可选输出参数，用于返回本帧 RSSI（dBm），不需要时可传 NULL
 * @return >0 实际接收到的有效载荷字节数；0 接收超时；-1 参数非法、缓冲不足或接收异常
 */
int rf_link_recv(uint8_t *buf,
                 uint8_t max_len,
                 uint32_t timeout_ms,
                 int8_t *rssi_dbm);

/**
 * @brief 在指定超时时间内阻塞接收一帧射频数据包并提取 SFD 硬件时间戳
 *
 * 射频核自动丢弃 CRC 错误帧，并在同步字（SFD）结束时刻锁存 4 MHz RAT 时间戳；
 * 返回值语义与 rf_link_recv() 完全一致。
 *
 * @param buf             接收有效载荷的输出缓冲区指针，不可为 NULL
 * @param max_len         输出缓冲区最大容量（字节），须大于 0
 * @param timeout_ms      接收超时时间（毫秒），范围 1 ~ 500000
 * @param rssi_dbm        可选输出参数，返回本帧 RSSI（dBm），不需要时可传 NULL
 * @param rx_sfd_rat_tick 可选输出参数，返回同步字结束时刻 4 MHz RAT 戳，可传 NULL
 * @return >0 实际接收到的有效载荷字节数；0 接收超时；-1 参数非法、缓冲不足或接收异常
 */
int rf_link_recv_ts(uint8_t *buf,
                    uint8_t max_len,
                    uint32_t timeout_ms,
                    int8_t *rssi_dbm,
                    uint32_t *rx_sfd_rat_tick);

/**
 * @brief 在当前信道上同槽链式执行发送并立即切入接收（免频综重锁）
 *
 * 以 bFsOff = 0 将 CMD_PROP_TX 与 CMD_PROP_RX 链接执行，发送完成后按
 * TRIG_REL_PREVEND 相对 TX 结束时刻等待最多 rx_timeout_ms 接收应答帧；
 * 返回前无论成败均会复位链式字段与接收触发器配置。
 *
 * @param tx_payload      待发送有效载荷指针，不可为 NULL
 * @param tx_len          待发送字节数，范围 1 ~ RF_LINK_MAX_PAYLOAD
 * @param rx_buf          接收应答帧的输出缓冲区指针，不可为 NULL
 * @param rx_max_len      接收缓冲区最大容量（字节），须大于 0
 * @param rx_timeout_ms   发送结束后的接收超时时间（毫秒），范围 1 ~ 500000
 * @param rssi_dbm        可选输出参数，返回应答帧 RSSI（dBm），可传 NULL
 * @param rx_sfd_rat_tick 可选输出参数，返回应答帧 SFD 的 4 MHz RAT 戳，可传 NULL
 * @return >0 实际接收字节数；0 TX 成功但 RX 超时；-1 未初始化/参数非法/TX 失败/RX 异常
 */
int rf_link_tx_then_rx(const uint8_t *tx_payload,
                       uint8_t tx_len,
                       uint8_t *rx_buf,
                       uint8_t rx_max_len,
                       uint32_t rx_timeout_ms,
                       int8_t *rssi_dbm,
                       uint32_t *rx_sfd_rat_tick);

/**
 * @brief 使用 CMD_PROP_TX_ADV 定时发送扩展长前导数据包
 *
 * 在有效载荷前自动预置 1 字节长度头（与 bVarLen = 1 接收端兼容），并重复发送
 * 前导码直到 preamble_ms（1 ~ RF_LINK_MAX_PREAMBLE_MS）到达后切入同步字；
 * preTime 额外计入固定 TX 启动补偿，确保实际空中前导不短于 preamble_ms。
 *
 * @param payload     待发送有效载荷指针，不可为 NULL
 * @param len         待发送字节数，范围 1 ~ RF_LINK_MAX_PAYLOAD
 * @param preamble_ms 扩展前导时长（毫秒），范围 1 ~ RF_LINK_MAX_PREAMBLE_MS
 * @return true 发送完成且状态正常，false 未初始化、参数非法或发射失败
 */
bool rf_link_send_long_preamble(const uint8_t *payload,
                                uint8_t len,
                                uint16_t preamble_ms);

/**
 * @brief 在总窗口内以低占空比周期嗅探 8 ms 长前导数据包
 *
 * 以 5.0 ms 步进循环执行 CMD_PROP_RX_SNIFF（RSSI + PQT 联合载波侦听，
 * 空闲约 0.34 ms 即退回休眠，csEndTime = 0.90 ms），跨 32 位 RAT 回绕
 * 安全判断窗口截止时刻。
 *
 * @param buf             接收有效载荷的输出缓冲区指针，不可为 NULL
 * @param max_len         输出缓冲区最大容量（字节），须大于 0
 * @param window_ms       总嗅探窗口时长（毫秒），范围 1 ~ 500000
 * @param rssi_thr_dbm    载波侦听 RSSI 门限（dBm），如 RF_LINK_SNIFF_RSSI_THR_DEFAULT
 * @param rssi_dbm        可选输出参数，返回捕获帧 RSSI（dBm），可传 NULL
 * @param rx_sfd_rat_tick 可选输出参数，返回捕获帧 SFD 的 4 MHz RAT 戳，可传 NULL
 * @return >0 实际接收字节数；0 窗口超时未捕获；-1 未初始化/参数非法/缓冲不足或错误
 */
int rf_link_rx_sniff(uint8_t *buf,
                     uint8_t max_len,
                     uint32_t window_ms,
                     int8_t rssi_thr_dbm,
                     int8_t *rssi_dbm,
                     uint32_t *rx_sfd_rat_tick);

/**
 * @brief 读取最近一次 rf_link_rx_sniff() 执行的状态统计
 *
 * 参数校验失败的调用不会覆盖已有统计；传入 NULL 时直接返回不做任何操作。
 *
 * @param stats 统计结果输出结构体指针，传入 NULL 时忽略
 */
void rf_link_get_last_sniff_stats(rf_link_sniff_stats_t *stats);

#endif                                                                         /* RF_LINK_H */
