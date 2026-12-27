#include <string.h>

#include "sync_rat_rtc.h"

/* 精确换算比值：2^23 / 4,000,000 = 32768 / 15625（无浮点损耗）。 */
#define SYNC_RATIO_NUM                 32768LL                                 /* RTCSUBSECINC 换算分子 */
#define SYNC_RATIO_DEN                 15625LL                                 /* RTCSUBSECINC 换算分母 */
#define SYNC_RATIO_HALF_DEN            7812LL                                  /* 四舍五入半值（floor(15625/2)） */
#define SYNC_MAX_VALID_FATHER_LEVEL    (SYNC_LEVEL_UNSYNCED - 2U)              /* 最大合法父层级（253） */

/**
 * @brief 将有符号 32 位整数限幅到 [min_val, max_val] 区间。
 */
static int32_t sync_clamp_i32(int32_t val, int32_t min_val, int32_t max_val)
{
    if (val < min_val)
    {
        return min_val;
    }
    if (val > max_val)
    {
        return max_val;
    }
    return val;
}

/**
 * @brief 校验父节点层级是否合法（须严格小于 254）。
 */
static bool sync_is_valid_father_level(uint8_t father_sync_level)
{
    return father_sync_level <= SYNC_MAX_VALID_FATHER_LEVEL;
}

/**
 * @brief 复位慢环 60 s OLS 线性回归窗口状态。
 */
static void sync_reset_slow_window(sync_rat_rtc_t *sync)
{
    sync->sum_x = 0LL;
    sync->sum_y = 0LL;
    sync->sum_xx = 0LL;
    sync->sum_xy = 0LL;
    sync->win_applied_u = 0;
    sync->win_e0 = 0;
    sync->win_elapsed_sec = 0U;
    sync->win_samples = 0U;
    sync->last_sample_x = 0U;
    sync->win_active = false;
}

/**
 * @brief 切入 SYNC_STATE_LOST 硬静默状态并复位失锁相关计数与回归窗口。
 */
static void sync_enter_lost(sync_rat_rtc_t *sync)
{
    if (sync->state == SYNC_STATE_LOCKED)
    {
        if (sync->sync_lost_count < UINT16_MAX)
        {
            sync->sync_lost_count++;
        }
    }
    sync->state = SYNC_STATE_LOST;
    sync->sync_level = SYNC_LEVEL_UNSYNCED;
    sync->consec_large_err = 0U;
    sync_reset_slow_window(sync);
}

/**
 * @brief 计算慢环 OLS 斜率并更新 RTCSUBSECINC 偏移（限幅 ±1678 LSB）。
 */
static void sync_finalize_slow_window(sync_rat_rtc_t *sync,
                                      sync_step_output_t *out_step)
{
    int64_t n = (int64_t)sync->win_samples;
    int64_t den = (n * sync->sum_xx) - (sync->sum_x * sync->sum_x);

    if (den > 0LL)
    {
        int64_t num = (n * sync->sum_xy) - (sync->sum_x * sync->sum_y);
        int64_t q = num / den;
        int64_t r = num % den;
        int64_t scaled = (q * SYNC_RATIO_NUM) + ((r * SYNC_RATIO_NUM) / den);
        int64_t delta_sub;
        int64_t cand_off;
        int32_t new_off;
        int32_t applied;

        if (scaled >= 0LL)
        {
            delta_sub = (scaled + SYNC_RATIO_HALF_DEN) / SYNC_RATIO_DEN;
        }
        else
        {
            delta_sub = (scaled - SYNC_RATIO_HALF_DEN) / SYNC_RATIO_DEN;
        }

        cand_off = (int64_t)sync->subsecinc_offset + delta_sub;
        if (cand_off > (int64_t)SYNC_SUBSECINC_MAX_DELTA)
        {
            new_off = SYNC_SUBSECINC_MAX_DELTA;
        }
        else if (cand_off < -(int64_t)SYNC_SUBSECINC_MAX_DELTA)
        {
            new_off = -SYNC_SUBSECINC_MAX_DELTA;
        }
        else
        {
            new_off = (int32_t)cand_off;
        }

        applied = new_off - sync->subsecinc_offset;
        sync->subsecinc_offset = new_off;
        sync->rtc_subsecinc = (uint32_t)((int32_t)SYNC_RTCSUBSECINC_NOMINAL +
                                         new_off);
        if (sync->slow_updates_count < UINT16_MAX)
        {
            sync->slow_updates_count++;
        }

        out_step->subsecinc_updated = true;
        out_step->subsecinc_delta_applied = applied;
    }

    sync_reset_slow_window(sync);
}

bool sync_loop_init(sync_rat_rtc_t *sync, bool is_root_sink)
{
    if (sync == NULL)
    {
        return false;
    }

    memset(sync, 0, sizeof(*sync));
    sync->is_root_sink = is_root_sink;
    sync->rtc_subsecinc = SYNC_RTCSUBSECINC_NOMINAL;

    if (is_root_sink)
    {
        sync->state = SYNC_STATE_LOCKED;
        sync->sync_level = SYNC_LEVEL_ROOT;
    }
    else
    {
        sync->state = SYNC_STATE_LOST;
        sync->sync_level = SYNC_LEVEL_UNSYNCED;
    }

    return true;
}

bool sync_loop_is_locked(const sync_rat_rtc_t *sync)
{
    return (sync != NULL) && (sync->state == SYNC_STATE_LOCKED);
}

bool sync_loop_tx_allowed(const sync_rat_rtc_t *sync)
{
    return (sync != NULL) && (sync->state == SYNC_STATE_LOCKED);
}

bool sync_loop_bcn_allowed(const sync_rat_rtc_t *sync)
{
    return (sync != NULL) && (sync->state == SYNC_STATE_LOCKED);
}

bool sync_loop_verify_allowed(const sync_rat_rtc_t *sync)
{
    return (sync != NULL) &&
           (!sync->is_root_sink) &&
           (sync->state == SYNC_STATE_LOST);
}

bool sync_loop_keepalive_due(const sync_rat_rtc_t *sync)
{
    return (sync != NULL) &&
           (!sync->is_root_sink) &&
           (sync->state == SYNC_STATE_LOCKED) &&
           (sync->sec_since_calib >= SYNC_KEEPALIVE_INTERVAL_SEC);
}

uint8_t sync_loop_level(const sync_rat_rtc_t *sync)
{
    if (sync == NULL)
    {
        return SYNC_LEVEL_UNSYNCED;
    }
    return sync->sync_level;
}

uint32_t sync_loop_rtc_subsecinc(const sync_rat_rtc_t *sync)
{
    if (sync == NULL)
    {
        return SYNC_RTCSUBSECINC_NOMINAL;
    }
    return sync->rtc_subsecinc;
}

int32_t sync_loop_subsecinc_offset(const sync_rat_rtc_t *sync)
{
    if (sync == NULL)
    {
        return 0;
    }
    return sync->subsecinc_offset;
}

uint32_t sync_loop_apply_phase_corr(uint32_t anchor_tick,
                                    int32_t phase_corr_ticks)
{
    if (phase_corr_ticks >= 0)
    {
        return anchor_tick - (uint32_t)phase_corr_ticks;
    }

    /* 负值取反前加 1 再补回 1，避免对 INT32_MIN 取负产生 UB。 */
    return anchor_tick + (uint32_t)(-(phase_corr_ticks + 1)) + 1U;
}

bool sync_loop_on_calib(sync_rat_rtc_t *sync,
                        uint8_t father_sync_level,
                        int16_t phase_err_ticks,
                        sync_step_output_t *out_step)
{
    int32_t err;
    int32_t abs_err;
    int32_t fast_step;

    if (out_step != NULL)
    {
        memset(out_step, 0, sizeof(*out_step));
    }

    if ((sync == NULL) || (out_step == NULL) || sync->is_root_sink)
    {
        return false;
    }

    if (!sync_is_valid_father_level(father_sync_level))
    {
        return false;
    }

    err = (int32_t)phase_err_ticks;

    /* 失锁状态下严禁通过常规校准解锁，仅返回粗对齐修正量供 W_byp 核验。 */
    if (sync->state == SYNC_STATE_LOST)
    {
        out_step->phase_corr_ticks = err;
        out_step->rtc_subsecinc = sync->rtc_subsecinc;
        out_step->state_changed = false;
        return true;
    }

    sync->sync_level = (uint8_t)(father_sync_level + 1U);
    sync->last_phase_err_ticks = err;
    abs_err = (err < 0) ? -err : err;

    /* 相位误差超门限检测：连续 2 帧触发 SYNC_LOST，单帧仅施加限幅快环。 */
    if (abs_err > SYNC_LOST_ERR_THRESHOLD_TICKS)
    {
        sync->consec_large_err++;
        if (sync->consec_large_err >= SYNC_LOST_CONSEC_FRAMES)
        {
            sync_enter_lost(sync);
            out_step->phase_corr_ticks = 0;
            out_step->rtc_subsecinc = sync->rtc_subsecinc;
            out_step->state_changed = true;
            return true;
        }

        fast_step = sync_clamp_i32(err / 2,
                                   -SYNC_FAST_CLAMP_TICKS,
                                   SYNC_FAST_CLAMP_TICKS);
        if (sync->win_active)
        {
            sync->win_applied_u += fast_step;
        }
        out_step->phase_corr_ticks = fast_step;
        out_step->rtc_subsecinc = sync->rtc_subsecinc;
        return true;
    }

    sync->consec_large_err = 0U;
    sync->sec_since_calib = 0U;
    fast_step = sync_clamp_i32(err / 2,
                               -SYNC_FAST_CLAMP_TICKS,
                               SYNC_FAST_CLAMP_TICKS);

    /* 在累加本次 fast_step 前用既有 win_applied_u 重建开环相位漂移 y_k。 */
    if (!sync->win_active)
    {
        sync_reset_slow_window(sync);
        sync->win_active = true;
        sync->win_e0 = err;
        sync->win_samples = 1U;
    }
    else if (sync->win_elapsed_sec > sync->last_sample_x)
    {
        int64_t x = (int64_t)sync->win_elapsed_sec;
        int64_t y = (int64_t)(err - sync->win_e0) +
                    (int64_t)sync->win_applied_u;

        sync->sum_x += x;
        sync->sum_y += y;
        sync->sum_xx += x * x;
        sync->sum_xy += x * y;
        sync->win_samples++;
        sync->last_sample_x = sync->win_elapsed_sec;
    }

    sync->win_applied_u += fast_step;

    if (sync->win_active &&
        (sync->win_elapsed_sec >= SYNC_SLOW_WINDOW_SEC) &&
        (sync->win_samples >= 2U))
    {
        sync_finalize_slow_window(sync, out_step);
    }

    out_step->phase_corr_ticks = fast_step;
    out_step->rtc_subsecinc = sync->rtc_subsecinc;
    return true;
}

bool sync_loop_on_sync_verify(sync_rat_rtc_t *sync,
                              uint8_t father_sync_level,
                              int16_t phase_err_ticks,
                              sync_step_output_t *out_step)
{
    int32_t err;
    int32_t abs_err;
    sync_state_t prev_state;

    if (out_step != NULL)
    {
        memset(out_step, 0, sizeof(*out_step));
    }

    if ((sync == NULL) || (out_step == NULL) || sync->is_root_sink)
    {
        return false;
    }

    if (!sync_is_valid_father_level(father_sync_level))
    {
        return false;
    }

    err = (int32_t)phase_err_ticks;
    abs_err = (err < 0) ? -err : err;

    if (abs_err < SYNC_VERIFY_UNLOCK_TICKS)
    {
        prev_state = sync->state;
        sync->state = SYNC_STATE_LOCKED;
        sync->sync_level = (uint8_t)(father_sync_level + 1U);
        sync->sec_since_calib = 0U;
        sync->consec_large_err = 0U;
        sync->last_phase_err_ticks = err;
        sync_reset_slow_window(sync);

        out_step->phase_corr_ticks = err;
        out_step->rtc_subsecinc = sync->rtc_subsecinc;
        out_step->state_changed = (prev_state != SYNC_STATE_LOCKED);
        return true;
    }

    /* 未达严格 < 0.80 ms 解锁门限：保持当前状态并输出粗对齐量供再次核验。 */
    out_step->phase_corr_ticks = err;
    out_step->rtc_subsecinc = sync->rtc_subsecinc;
    return false;
}

bool sync_loop_tick(sync_rat_rtc_t *sync, uint32_t delta_sec)
{
    if ((sync == NULL) ||
        sync->is_root_sink ||
        (sync->state != SYNC_STATE_LOCKED))
    {
        return false;
    }

    if (delta_sec > (UINT32_MAX - sync->sec_since_calib))
    {
        sync->sec_since_calib = UINT32_MAX;
    }
    else
    {
        sync->sec_since_calib += delta_sec;
    }

    if (sync->win_active)
    {
        if (delta_sec > (uint32_t)(UINT16_MAX - sync->win_elapsed_sec))
        {
            sync->win_elapsed_sec = UINT16_MAX;
        }
        else
        {
            sync->win_elapsed_sec = (uint16_t)(sync->win_elapsed_sec +
                                               delta_sec);
        }
    }

    if (sync->sec_since_calib > SYNC_CALIB_TIMEOUT_SEC)
    {
        sync_enter_lost(sync);
        return true;
    }

    return false;
}

void sync_loop_force_lost(sync_rat_rtc_t *sync)
{
    if ((sync == NULL) || sync->is_root_sink)
    {
        return;
    }

    sync_enter_lost(sync);
}
