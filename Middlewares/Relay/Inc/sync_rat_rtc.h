#ifndef SYNC_RAT_RTC_H
#define SYNC_RAT_RTC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "proto_v3.h"

/*
 * V3.0 反向层次化多跳时钟同步双环与 SYNC_LOST 硬静默引擎接口。
 * 约束：零动态堆分配、零浮点运算、零 TI-RTOS 依赖；
 * 所有时间修正采用无符号回绕安全算术与 64 位整数 OLS 线性回归。
 */

/* 核心时钟同步常量（V3.0 冻结规格）。 */
#define SYNC_RAT_TICKS_PER_US          4                                       /* 4 MHz RAT：0.25 us/tick */
#define SYNC_FAST_CLAMP_TICKS          400                                     /* 快环单步限幅：±100.00 us */
#define SYNC_LOST_ERR_THRESHOLD_TICKS  6000                                    /* 失锁门限：|phase_err| > 1.50 ms */
#define SYNC_LOST_CONSEC_FRAMES        2U                                      /* 连续 2 帧超限触发 SYNC_LOST */
#define SYNC_VERIFY_UNLOCK_TICKS       3200                                    /* 解锁门限：|phase_err| < 0.80 ms */
#define SYNC_KEEPALIVE_INTERVAL_SEC    10U                                     /* 空闲保活对时间隔（秒） */
#define SYNC_CALIB_TIMEOUT_SEC         30U                                     /* 未获校准失锁超时（秒） */
#define SYNC_SLOW_WINDOW_SEC           60U                                     /* 慢环温漂拟合窗口（秒） */
#define SYNC_RTCSUBSECINC_NOMINAL      0x00800000UL                            /* CC1310 标称 2^23 (~0.1192 ppm/LSB) */
#define SYNC_SUBSECINC_MAX_DELTA       1678                                    /* ±200 ppm 安全限幅（LSB） */
#define SYNC_LEVEL_ROOT                0U                                      /* 汇聚节点时钟根层级 0 */
#define SYNC_LEVEL_UNSYNCED            0xFFU                                   /* 未同步/失锁层级哨兵值 */
#define SYNC_SRAM_BUDGET_BYTES         450U                                    /* 模块静态 SRAM 预算上限（字节） */

/**
 * @brief 中继时钟同步状态枚举。
 */
typedef enum
{
    SYNC_STATE_LOST = 0U,                                                      /* 失锁硬静默：禁 W_pipe 与 AREA_BCN */
    SYNC_STATE_LOCKED = 1U                                                     /* 已锁定：允许数据转发与信标广播 */
} sync_state_t;

/**
 * @brief 同步引擎单步输出结构体。
 */
typedef struct
{
    int32_t phase_corr_ticks;                                                  /* 下个超帧锚点修正量（anchor - corr） */
    uint32_t rtc_subsecinc;                                                    /* 当前生效的 RTCSUBSECINC 目标值 */
    int32_t subsecinc_delta_applied;                                           /* 本步慢环施加的增量（未更新为 0） */
    bool subsecinc_updated;                                                    /* 本步是否触发 60 s 慢环更新 */
    bool state_changed;                                                        /* 本步是否发生 LOST <-> LOCKED 切换 */
} sync_step_output_t;

/**
 * @brief 反向层次化多跳时钟同步双环引擎上下文。
 * @note 静态内存占用须 <= SYNC_SRAM_BUDGET_BYTES（450 B）。
 */
typedef struct
{
    int64_t sum_x;                                                             /* 慢环 OLS 累积和 Σx */
    int64_t sum_y;                                                             /* 慢环 OLS 累积和 Σy */
    int64_t sum_xx;                                                            /* 慢环 OLS 累积和 Σx^2 */
    int64_t sum_xy;                                                            /* 慢环 OLS 累积和 Σxy */
    int32_t win_applied_u;                                                     /* 窗口内已施加的快环校正和 Σu */
    int32_t win_e0;                                                            /* 窗口首样本相偏 e0 */
    int32_t subsecinc_offset;                                                  /* 相对标称值的有符号偏移（±1678） */
    int32_t last_phase_err_ticks;                                              /* 最近一次收到的相位误差 */
    uint32_t rtc_subsecinc;                                                    /* 当前 RTCSUBSECINC 寄存器值 */
    uint32_t sec_since_calib;                                                  /* 距上次有效校准经过秒数 */
    uint16_t win_elapsed_sec;                                                  /* 当前 60 s 慢环窗口已过秒数 */
    uint16_t win_samples;                                                      /* 当前窗口回归采样点数 */
    uint16_t last_sample_x;                                                    /* 上一次采样点时刻 x（秒） */
    uint16_t sync_lost_count;                                                  /* 历史失锁次数统计 */
    uint16_t slow_updates_count;                                               /* 慢环 RTCSUBSECINC 更新次数 */
    sync_state_t state;                                                        /* 当前同步状态 */
    uint8_t sync_level;                                                        /* 当前时钟树层级（0=根，0xFF=失锁） */
    uint8_t consec_large_err;                                                  /* 连续超限帧计数 */
    bool is_root_sink;                                                         /* 是否为汇聚节点时钟根 */
    bool win_active;                                                           /* 慢环回归窗口是否激活 */
} sync_rat_rtc_t;

/**
 * @brief 初始化时钟同步双环引擎。
 * @note 汇聚节点（is_root_sink == true）初始化为 LOCKED 且层级 0；
 *       普通中继冷启动默认进入 SYNC_STATE_LOST 硬静默且层级 0xFF。
 * @param sync         同步引擎上下文指针。
 * @param is_root_sink 是否为汇聚节点时钟根。
 * @return 初始化成功返回 true，sync 为 NULL 返回 false。
 */
bool sync_loop_init(sync_rat_rtc_t *sync, bool is_root_sink);

/**
 * @brief 查询引擎是否处于 LOCKED 同步状态。
 * @param sync 同步引擎上下文指针。
 * @return 已锁定返回 true，否则返回 false。
 */
bool sync_loop_is_locked(const sync_rat_rtc_t *sync);

/**
 * @brief 查询是否允许在 W_pipe 窗口发射链式数据帧。
 * @note LOCKED 状态允许发射，LOST 状态执行硬静默禁发。
 * @param sync 同步引擎上下文指针。
 * @return 允许发射返回 true，否则返回 false。
 */
bool sync_loop_tx_allowed(const sync_rat_rtc_t *sync);

/**
 * @brief 查询是否允许广播区域信标 AREA_BCN。
 * @note LOCKED 状态允许广播，LOST 状态执行硬静默禁发。
 * @param sync 同步引擎上下文指针。
 * @return 允许广播返回 true，否则返回 false。
 */
bool sync_loop_bcn_allowed(const sync_rat_rtc_t *sync);

/**
 * @brief 查询是否允许在 W_byp 窗口发送解锁校时帧 SYNC_VERIFY。
 * @note 仅非根中继处于 SYNC_STATE_LOST 时返回 true。
 * @param sync 同步引擎上下文指针。
 * @return 允许发送校时验证帧返回 true，否则返回 false。
 */
bool sync_loop_verify_allowed(const sync_rat_rtc_t *sync);

/**
 * @brief 查询是否到达 10 s 空闲保活对时发送时刻。
 * @note 仅非根中继处于 LOCKED 且距上次有效校准 >= 10 s 时返回 true。
 * @param sync 同步引擎上下文指针。
 * @return 需要发送保活对时返回 true，否则返回 false。
 */
bool sync_loop_keepalive_due(const sync_rat_rtc_t *sync);

/**
 * @brief 获取当前时钟树同步层级。
 * @param sync 同步引擎上下文指针。
 * @return 同步层级（0=根，1..254=普通中继，0xFF=未同步/失锁）。
 */
uint8_t sync_loop_level(const sync_rat_rtc_t *sync);

/**
 * @brief 获取当前生效的 RTCSUBSECINC 目标寄存器值。
 * @param sync 同步引擎上下文指针。
 * @return 当前 RTCSUBSECINC 值；sync 为 NULL 时返回标称值。
 */
uint32_t sync_loop_rtc_subsecinc(const sync_rat_rtc_t *sync);

/**
 * @brief 获取当前 RTCSUBSECINC 相对标称值的有符号偏移量。
 * @param sync 同步引擎上下文指针。
 * @return 有符号偏移量（单位 LSB，范围 ±SYNC_SUBSECINC_MAX_DELTA）。
 */
int32_t sync_loop_subsecinc_offset(const sync_rat_rtc_t *sync);

/**
 * @brief 无符号回绕与 UB 安全地将相位修正量应用到超帧锚点。
 * @note 计算结果等价于模 2^32 的 (anchor_tick - phase_corr_ticks)，
 *       完全兼容 INT32_MIN 且不触发有符号溢出未定义行为。
 * @param anchor_tick      当前超帧锚点时间戳（4 MHz RAT tick）。
 * @param phase_corr_ticks 相位修正量（sync_step_output_t.phase_corr_ticks）。
 * @return 修正后的下一个超帧锚点时间戳。
 */
uint32_t sync_loop_apply_phase_corr(uint32_t anchor_tick,
                                    int32_t phase_corr_ticks);

/**
 * @brief 处理来自 CHAIN_ACK 或 KEEPALIVE_SYNC 的反向相位校准样本。
 * @note 处于 SYNC_STATE_LOST 时严禁直接解锁，仅输出粗相位对齐供 W_byp 核验；
 *       处于 LOCKED 时执行失锁检测、快环阻尼校正及 60 s 慢环 OLS 频漂补偿。
 * @param sync              同步引擎上下文指针。
 * @param father_sync_level 父节点时钟树层级（须 < 254）。
 * @param phase_err_ticks   父节点测得的相位误差（0.25 us/LSB）。
 * @param out_step          单步输出结构体指针。
 * @return 参数合法且处理成功返回 true，拒绝或非法参数返回 false。
 */
bool sync_loop_on_calib(sync_rat_rtc_t *sync,
                        uint8_t father_sync_level,
                        int16_t phase_err_ticks,
                        sync_step_output_t *out_step);

/**
 * @brief 处理 W_byp 窗口收到的 SYNC_VERIFY 解锁校时验证响应。
 * @note 仅当 |phase_err_ticks| < 3200（0.80 ms）时解锁至 LOCKED 状态，
 *       并一次性剥离残余误差；否则保持硬静默并输出粗对齐量供再次核验。
 * @param sync              同步引擎上下文指针。
 * @param father_sync_level 父节点时钟树层级（须 < 254）。
 * @param phase_err_ticks   父节点测得的相位误差（0.25 us/LSB）。
 * @param out_step          单步输出结构体指针。
 * @return 解锁成功返回 true；未达门限、根节点或非法参数返回 false。
 */
bool sync_loop_on_sync_verify(sync_rat_rtc_t *sync,
                              uint8_t father_sync_level,
                              int16_t phase_err_ticks,
                              sync_step_output_t *out_step);

/**
 * @brief 推进同步引擎内部秒级计时器并检查 30 s 校准超时。
 * @note 采用饱和无溢出累加；LOCKED 态下 sec_since_calib > 30 s 时切入 LOST。
 * @param sync      同步引擎上下文指针。
 * @param delta_sec 本次推进的秒数。
 * @return 本步触发超时失锁返回 true，否则返回 false。
 */
bool sync_loop_tick(sync_rat_rtc_t *sync, uint32_t delta_sec);

/**
 * @brief 强制非根中继进入 SYNC_STATE_LOST 硬静默状态。
 * @note 供上层在父节点切换、链路重置或异常恢复时调用；对汇聚根节点无效。
 * @param sync 同步引擎上下文指针。
 */
void sync_loop_force_lost(sync_rat_rtc_t *sync);

#endif                                                                         /* SYNC_RAT_RTC_H */
