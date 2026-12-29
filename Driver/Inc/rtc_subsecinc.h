#ifndef RTC_SUBSECINC_H
#define RTC_SUBSECINC_H

#include <stdbool.h>
#include <stdint.h>

/*
 * CC1310 AON_RTC:SUBSECINC 硬件微调驱动（经 AUX_WUC 握手通道安全更新）。
 * 调用约束：
 *   1. 仅允许在射频空闲期 / 超帧保护带（T_guard_sf）内调用，严禁与 RF 活动态
 *      或 RAT-RTC 同步并发执行；
 *   2. 仅适用于 CCFG 配置为 XOSC_LF 的硬件板（PowerCC26XX calLF == false，
 *      不会在后台自动覆写 AON_RTC:SUBSECINC）。
 */

#define RTC_SUBSECINC_NOMINAL            0x00800000UL                          /* 标称 2^23 (~0.1192 ppm/LSB) */
#define RTC_SUBSECINC_MAX_DELTA          1678U                                 /* ±200 ppm 安全限幅（LSB） */
#define RTC_SUBSECINC_MIN                (RTC_SUBSECINC_NOMINAL - RTC_SUBSECINC_MAX_DELTA)
#define RTC_SUBSECINC_MAX                (RTC_SUBSECINC_NOMINAL + RTC_SUBSECINC_MAX_DELTA)
#define RTC_SUBSECINC_MASK               0x00FFFFFFUL                          /* SUBSECINC 有效 24 位掩码 */
#define RTC_SUBSECINC_AUX_TIMEOUT_LOOPS  30000U                                /* AUX 上电等待循环上限 */
#define RTC_SUBSECINC_ACK_TIMEOUT_LOOPS  30000U                                /* UPD_ACK 握手等待循环上限 */

/**
 * @brief SUBSECINC 硬件微调操作状态码。
 */
typedef enum
{
    RTC_SUBSECINC_OK = 0U,                                                     /* 成功（含值未变化免写直返） */
    RTC_SUBSECINC_ERR_RANGE = 1U,                                              /* 目标值或偏移超出 ±200 ppm 范围 */
    RTC_SUBSECINC_ERR_AUX_TIMEOUT = 2U,                                        /* AUX 电源域唤醒等待超时 */
    RTC_SUBSECINC_ERR_ACK_TIMEOUT = 3U,                                        /* AUX_WUC UPD_ACK 握手超时 */
    RTC_SUBSECINC_ERR_VERIFY = 4U                                              /* AON_RTC:SUBSECINC 回读校验失败 */
} rtc_subsecinc_status_t;

/**
 * @brief SUBSECINC 驱动运行统计与诊断信息。
 */
typedef struct
{
    uint32_t apply_count;                                                      /* 实际写入并校验成功次数 */
    uint32_t noop_count;                                                       /* 与当前硬件值一致跳过写入次数 */
    uint32_t range_reject_count;                                               /* 参数越界拒绝次数 */
    uint32_t aux_timeout_count;                                                /* AUX 上电超时次数 */
    uint32_t ack_timeout_count;                                                /* UPD_ACK 握手超时次数 */
    uint32_t verify_fail_count;                                                /* 回读校验不一致次数 */
    uint32_t last_applied;                                                     /* 最近一次成功施加的 24 位值 */
    uint32_t last_readback;                                                    /* 最近一次硬件回读的 24 位值 */
} rtc_subsecinc_stats_t;

/**
 * @brief 校验目标 SUBSECINC 值是否处于标称 ±200 ppm 安全区间内。
 *
 * @param value 待校验的 SUBSECINC 数值。
 * @return true 合法，false 越界。
 */
bool rtc_subsecinc_is_valid(uint32_t value);

/**
 * @brief 查询当前 CCFG 低频时钟源是否配置为外部 32.768 kHz 晶振（XOSC_LF）。
 *
 * @return true 为 XOSC_LF，false 为 RCOSC_LF 等其他时钟源。
 */
bool rtc_subsecinc_is_xosc_lf(void);

/**
 * @brief 读取当前 AON_RTC:SUBSECINC 寄存器 24 位有效值。
 *
 * @return 当前生效的 SUBSECINC（已屏蔽高 8 位）。
 */
uint32_t rtc_subsecinc_read(void);

/**
 * @brief 读取当前 AON_RTC 64 位计数器值（高 32 位秒，低 32 位亚秒）。
 *
 * @return 64 位 AON_RTC 当前计数值。
 */
uint64_t rtc_subsecinc_read_aon_rtc_64(void);

/**
 * @brief 通过 AUX_WUC 握手安全更新 AON_RTC:SUBSECINC 目标值。
 *
 * @note 仅应在射频空闲 / T_guard_sf 保护带且板卡使用 XOSC_LF 时调用；
 *       若目标值与当前硬件值一致，则在临界区内直接计为 noop 并返回 OK。
 *
 * @param target_subsecinc 目标 24 位值，须在 [RTC_SUBSECINC_MIN, RTC_SUBSECINC_MAX]。
 * @return 操作状态码，详见 rtc_subsecinc_status_t。
 */
rtc_subsecinc_status_t rtc_subsecinc_apply(uint32_t target_subsecinc);

/**
 * @brief 按相对标称值的有符号偏移量（LSB）更新 AON_RTC:SUBSECINC。
 *
 * @param delta_lsb 相对 RTC_SUBSECINC_NOMINAL 的偏移，范围 ±RTC_SUBSECINC_MAX_DELTA。
 * @return 操作状态码，详见 rtc_subsecinc_status_t。
 */
rtc_subsecinc_status_t rtc_subsecinc_apply_offset(int32_t delta_lsb);

/**
 * @brief 将 AON_RTC:SUBSECINC 恢复为标称值 0x00800000UL。
 *
 * @return 操作状态码，详见 rtc_subsecinc_status_t。
 */
rtc_subsecinc_status_t rtc_subsecinc_reset_nominal(void);

/**
 * @brief 读取驱动统计信息快照。
 *
 * @param stats 输出统计结构体指针，为 NULL 时直接返回。
 */
void rtc_subsecinc_get_stats(rtc_subsecinc_stats_t *stats);

/**
 * @brief 清零驱动统计信息与最近记录值。
 */
void rtc_subsecinc_reset_stats(void);

#endif                                                                         /* RTC_SUBSECINC_H */
