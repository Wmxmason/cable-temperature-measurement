#include <limits.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "sync_rat_rtc.h"

#define TEST_ASSERT(cond)                                                      \
    do                                                                         \
    {                                                                          \
        if (!(cond))                                                           \
        {                                                                      \
            fprintf(stderr,                                                    \
                    "FAIL at %s:%d: %s\n",                                     \
                    __FILE__,                                                  \
                    __LINE__,                                                  \
                    #cond);                                                    \
            exit(1);                                                           \
        }                                                                      \
    } while (0)

#define RAT_TICKS_PER_SEC       4000000.0                                      /* 4 MHz RAT 每秒 tick 数 */
#define SUBSECINC_NOMINAL_D     8388608.0                                      /* 2^23 标称值 */
#define PPM_SCALE_D             1000000.0                                      /* 百万分比换算系数 */

/**
 * @brief 确定性伪随机整数（用于可复现测量抖动注入，[-amp, +amp]）。
 */
static int32_t test_jitter(uint32_t *state, int32_t amp)
{
    uint32_t x = *state;

    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return (int32_t)(x % (uint32_t)(2 * amp + 1)) - amp;
}

/**
 * @brief 用例 1：SRAM 预算、空指针/非法父层级防御与 UB 安全回绕修正。
 */
static void test_budget_guards_and_wrap(void)
{
    sync_rat_rtc_t sync;
    sync_step_output_t out;

    TEST_ASSERT(sizeof(sync_rat_rtc_t) <= SYNC_SRAM_BUDGET_BYTES);
    printf("[INFO] sizeof(sync_rat_rtc_t) = %lu bytes (budget %u bytes)\n",
           (unsigned long)sizeof(sync_rat_rtc_t),
           (unsigned int)SYNC_SRAM_BUDGET_BYTES);

    TEST_ASSERT(!sync_loop_init(NULL, false));
    TEST_ASSERT(!sync_loop_is_locked(NULL));
    TEST_ASSERT(!sync_loop_tx_allowed(NULL));
    TEST_ASSERT(!sync_loop_bcn_allowed(NULL));
    TEST_ASSERT(!sync_loop_verify_allowed(NULL));
    TEST_ASSERT(!sync_loop_keepalive_due(NULL));
    TEST_ASSERT(sync_loop_level(NULL) == SYNC_LEVEL_UNSYNCED);
    TEST_ASSERT(sync_loop_rtc_subsecinc(NULL) == SYNC_RTCSUBSECINC_NOMINAL);
    TEST_ASSERT(sync_loop_subsecinc_offset(NULL) == 0);
    TEST_ASSERT(!sync_loop_tick(NULL, 1U));
    sync_loop_force_lost(NULL);

    TEST_ASSERT(sync_loop_init(&sync, false));
    TEST_ASSERT(!sync_loop_on_calib(NULL, 0U, 0, &out));
    TEST_ASSERT(!sync_loop_on_calib(&sync, 0U, 0, NULL));
    TEST_ASSERT(!sync_loop_on_calib(&sync, 254U, 0, &out));
    TEST_ASSERT(!sync_loop_on_calib(&sync, 255U, 0, &out));
    TEST_ASSERT(!sync_loop_on_sync_verify(NULL, 0U, 0, &out));
    TEST_ASSERT(!sync_loop_on_sync_verify(&sync, 0U, 0, NULL));
    TEST_ASSERT(!sync_loop_on_sync_verify(&sync, 254U, 0, &out));
    TEST_ASSERT(!sync_loop_on_sync_verify(&sync, 255U, 0, &out));

    /* 验证 32 位回绕与 INT32_MIN 边界完全 UB 安全。 */
    TEST_ASSERT(sync_loop_apply_phase_corr(100U, 200) == 0xFFFFFF9CU);
    TEST_ASSERT(sync_loop_apply_phase_corr(0xFFFFFF9CU, -200) == 100U);
    TEST_ASSERT(sync_loop_apply_phase_corr(0U, INT32_MIN) == 0x80000000U);
    TEST_ASSERT(sync_loop_apply_phase_corr(0x80000000U, INT32_MIN) == 0U);
    TEST_ASSERT(sync_loop_apply_phase_corr(0x12345678U, 0) == 0x12345678U);
    TEST_ASSERT(sync_loop_apply_phase_corr(0U, INT32_MAX) == 0x80000001U);
}

/**
 * @brief 用例 2：汇聚根节点与普通中继冷启动默认行为。
 */
static void test_root_and_cold_start(void)
{
    sync_rat_rtc_t root;
    sync_rat_rtc_t relay;
    sync_step_output_t out;

    TEST_ASSERT(sync_loop_init(&root, true));
    TEST_ASSERT(sync_loop_is_locked(&root));
    TEST_ASSERT(sync_loop_tx_allowed(&root));
    TEST_ASSERT(sync_loop_bcn_allowed(&root));
    TEST_ASSERT(!sync_loop_verify_allowed(&root));
    TEST_ASSERT(!sync_loop_keepalive_due(&root));
    TEST_ASSERT(sync_loop_level(&root) == SYNC_LEVEL_ROOT);
    TEST_ASSERT(sync_loop_rtc_subsecinc(&root) == SYNC_RTCSUBSECINC_NOMINAL);
    TEST_ASSERT(!sync_loop_on_calib(&root, 0U, 100, &out));
    TEST_ASSERT(!sync_loop_on_sync_verify(&root, 0U, 0, &out));
    TEST_ASSERT(!sync_loop_tick(&root, 1000U));
    sync_loop_force_lost(&root);
    TEST_ASSERT(sync_loop_is_locked(&root));
    TEST_ASSERT(sync_loop_level(&root) == SYNC_LEVEL_ROOT);

    TEST_ASSERT(sync_loop_init(&relay, false));
    TEST_ASSERT(!sync_loop_is_locked(&relay));
    TEST_ASSERT(!sync_loop_tx_allowed(&relay));
    TEST_ASSERT(!sync_loop_bcn_allowed(&relay));
    TEST_ASSERT(sync_loop_verify_allowed(&relay));
    TEST_ASSERT(!sync_loop_keepalive_due(&relay));
    TEST_ASSERT(sync_loop_level(&relay) == SYNC_LEVEL_UNSYNCED);
}

/**
 * @brief 用例 3：SYNC_LOST 严禁常规校准解锁，仅 SYNC_VERIFY < 3200 解锁。
 */
static void test_lost_unlock_boundary(void)
{
    sync_rat_rtc_t sync;
    sync_step_output_t out;

    TEST_ASSERT(sync_loop_init(&sync, false));

    /* LOST 下收到常规校准绝不能解锁，仅输出粗对齐修正量。 */
    TEST_ASSERT(sync_loop_on_calib(&sync, 2U, 1234, &out));
    TEST_ASSERT(!sync_loop_is_locked(&sync));
    TEST_ASSERT(!sync_loop_tx_allowed(&sync));
    TEST_ASSERT(!sync_loop_bcn_allowed(&sync));
    TEST_ASSERT(out.phase_corr_ticks == 1234);
    TEST_ASSERT(!out.state_changed);
    TEST_ASSERT(sync_loop_level(&sync) == SYNC_LEVEL_UNSYNCED);

    /* 边界 ±3200 ticks (0.80 ms) 必须拒绝解锁。 */
    TEST_ASSERT(!sync_loop_on_sync_verify(&sync, 2U, 3200, &out));
    TEST_ASSERT(!sync_loop_is_locked(&sync));
    TEST_ASSERT(out.phase_corr_ticks == 3200);
    TEST_ASSERT(!out.state_changed);

    TEST_ASSERT(!sync_loop_on_sync_verify(&sync, 2U, -3200, &out));
    TEST_ASSERT(!sync_loop_is_locked(&sync));
    TEST_ASSERT(out.phase_corr_ticks == -3200);
    TEST_ASSERT(!out.state_changed);

    /* +3199 精准解锁，一次性剥离残余误差。 */
    TEST_ASSERT(sync_loop_on_sync_verify(&sync, 2U, 3199, &out));
    TEST_ASSERT(sync_loop_is_locked(&sync));
    TEST_ASSERT(sync_loop_tx_allowed(&sync));
    TEST_ASSERT(sync_loop_bcn_allowed(&sync));
    TEST_ASSERT(!sync_loop_verify_allowed(&sync));
    TEST_ASSERT(sync_loop_level(&sync) == 3U);
    TEST_ASSERT(out.phase_corr_ticks == 3199);
    TEST_ASSERT(out.state_changed);

    /* 强制失锁后再测试 -3199 边界解锁。 */
    sync_loop_force_lost(&sync);
    TEST_ASSERT(!sync_loop_is_locked(&sync));
    TEST_ASSERT(sync_loop_verify_allowed(&sync));
    TEST_ASSERT(sync_loop_level(&sync) == SYNC_LEVEL_UNSYNCED);
    TEST_ASSERT(sync.sync_lost_count == 1U);

    TEST_ASSERT(sync_loop_on_sync_verify(&sync, 1U, -3199, &out));
    TEST_ASSERT(sync_loop_is_locked(&sync));
    TEST_ASSERT(sync_loop_level(&sync) == 2U);
    TEST_ASSERT(out.phase_corr_ticks == -3199);
    TEST_ASSERT(out.state_changed);
}

/**
 * @brief 用例 4：快环 alpha=0.5 阻尼系数、±400 ticks 限幅与阶跃无过冲收敛。
 */
static void test_fast_loop_damping_and_clamp(void)
{
    sync_rat_rtc_t sync;
    sync_step_output_t out;
    int32_t err;
    uint32_t i;

    TEST_ASSERT(sync_loop_init(&sync, false));
    TEST_ASSERT(sync_loop_on_sync_verify(&sync, 0U, 0, &out));

    TEST_ASSERT(sync_loop_on_calib(&sync, 0U, 200, &out));
    TEST_ASSERT(out.phase_corr_ticks == 100);
    TEST_ASSERT(sync_loop_on_calib(&sync, 0U, -200, &out));
    TEST_ASSERT(out.phase_corr_ticks == -100);
    TEST_ASSERT(sync_loop_on_calib(&sync, 0U, 2000, &out));
    TEST_ASSERT(out.phase_corr_ticks == 400);
    TEST_ASSERT(sync_loop_on_calib(&sync, 0U, -2000, &out));
    TEST_ASSERT(out.phase_corr_ticks == -400);

    /* +1200 ticks 阶跃响应：单调收敛且绝不过冲。 */
    TEST_ASSERT(sync_loop_init(&sync, false));
    TEST_ASSERT(sync_loop_on_sync_verify(&sync, 0U, 0, &out));
    err = 1200;
    for (i = 0U; i < 12U; i++)
    {
        int32_t prev_err = err;

        TEST_ASSERT(sync_loop_on_calib(&sync, 0U, (int16_t)err, &out));
        err -= out.phase_corr_ticks;
        TEST_ASSERT(err >= 0);
        TEST_ASSERT(err <= prev_err);
    }
    TEST_ASSERT(err <= 1);
}

/**
 * @brief 离散双节点物理闭环仿真辅助函数。
 * @note 模拟真实频偏、温漂斜坡、测量抖动与每秒多帧校准。
 */
static void run_slow_loop_scenario(const char *name,
                                   double initial_ppm,
                                   double ramp_ppm_per_sec,
                                   int32_t jitter_amp_ticks,
                                   uint32_t frames_per_sec,
                                   uint32_t total_sec,
                                   double max_residual_ppm)
{
    sync_rat_rtc_t sync;
    sync_step_output_t out;
    double phase_ticks = 0.0;
    uint32_t rng = 0x13572468U;
    uint32_t t;
    uint32_t f;
    double final_true_ppm;
    double applied_ppm;
    double residual_ppm;
    double max_10s_drift_ticks;

    TEST_ASSERT(sync_loop_init(&sync, false));
    TEST_ASSERT(sync_loop_on_sync_verify(&sync, 0U, 0, &out));

    for (t = 0U; t <= total_sec; t++)
    {
        double true_ppm = initial_ppm + ramp_ppm_per_sec * (double)t;
        double comp_ppm = ((double)sync_loop_subsecinc_offset(&sync) *
                           PPM_SCALE_D) /
                          SUBSECINC_NOMINAL_D;
        /* 子节点净频偏 (true + comp) 为正时相对父节点每 s 提前（负向）漂移。 */
        double drift_ticks_per_sec = -((true_ppm + comp_ppm) * 1.0e-6) *
                                     RAT_TICKS_PER_SEC;

        if (t > 0U)
        {
            TEST_ASSERT(!sync_loop_tick(&sync, 1U));
            phase_ticks += drift_ticks_per_sec;
        }

        for (f = 0U; f < frames_per_sec; f++)
        {
            int32_t j = (jitter_amp_ticks > 0) ?
                        test_jitter(&rng, jitter_amp_ticks) :
                        0;
            int16_t meas = proto_clamp_phase_err_ticks((int32_t)llround(
                                                           phase_ticks) + j);

            TEST_ASSERT(sync_loop_on_calib(&sync, 0U, meas, &out));
            phase_ticks -= (double)out.phase_corr_ticks;
        }
    }

    final_true_ppm = initial_ppm + ramp_ppm_per_sec * (double)total_sec;
    applied_ppm = ((double)sync_loop_subsecinc_offset(&sync) *
                   PPM_SCALE_D) /
                  SUBSECINC_NOMINAL_D;
    residual_ppm = fabs(applied_ppm + final_true_ppm);
    max_10s_drift_ticks = residual_ppm * 1.0e-6 * RAT_TICKS_PER_SEC * 10.0;

    printf("[SIM] %-28s true=%+7.2f ppm comp=%+7.2f ppm resid=%.4f ppm "
           "10s_drift=%.2f ticks updates=%u\n",
           name,
           final_true_ppm,
           applied_ppm,
           residual_ppm,
           max_10s_drift_ticks,
           (unsigned int)sync.slow_updates_count);

    TEST_ASSERT(sync_loop_is_locked(&sync));
    TEST_ASSERT(sync.slow_updates_count >= 1U);
    TEST_ASSERT(residual_ppm < max_residual_ppm);
    if (ramp_ppm_per_sec == 0.0)
    {
        TEST_ASSERT(max_10s_drift_ticks < 20.0);
    }
}

/**
 * @brief 用例 5：慢环 60 s OLS 闭环精度（< ±0.5 ppm）与 ±200 ppm 安全限幅。
 */
static void test_slow_loop_closed_sim_and_clamp(void)
{
    sync_rat_rtc_t sync;
    sync_step_output_t out;
    double phase_ticks;
    uint32_t t;

    run_slow_loop_scenario("fast_+45ppm",
                           45.0, 0.0, 0, 1U, 60U, 0.5);
    run_slow_loop_scenario("slow_-80ppm",
                           -80.0, 0.0, 0, 1U, 60U, 0.5);
    run_slow_loop_scenario("fast_+45ppm_jitter40_3fps",
                           45.0, 0.0, 40, 3U, 60U, 0.5);
    run_slow_loop_scenario("temp_ramp_+20_to_+55ppm",
                           20.0, (35.0 / 180.0), 15, 2U, 180U, 7.0);

    /* 验证极端 +300 ppm / -300 ppm 限幅于 ±SYNC_SUBSECINC_MAX_DELTA。 */
    TEST_ASSERT(sync_loop_init(&sync, false));
    TEST_ASSERT(sync_loop_on_sync_verify(&sync, 0U, 0, &out));
    phase_ticks = 0.0;
    for (t = 0U; t <= 60U; t++)
    {
        uint32_t f;
        double comp_ppm = ((double)sync_loop_subsecinc_offset(&sync) *
                           PPM_SCALE_D) /
                          SUBSECINC_NOMINAL_D;
        if (t > 0U)
        {
            TEST_ASSERT(!sync_loop_tick(&sync, 1U));
            phase_ticks += -((300.0 + comp_ppm) * 1.0e-6) * RAT_TICKS_PER_SEC;
        }
        /* 每秒 4 帧确保快环能跟踪 1200 ticks/s 频偏而不误触连续超限失锁。 */
        for (f = 0U; f < 4U; f++)
        {
            TEST_ASSERT(sync_loop_on_calib(&sync,
                                           0U,
                                           proto_clamp_phase_err_ticks(
                                               (int32_t)llround(phase_ticks)),
                                           &out));
            phase_ticks -= (double)out.phase_corr_ticks;
        }
    }
    TEST_ASSERT(sync_loop_is_locked(&sync));
    TEST_ASSERT(sync_loop_subsecinc_offset(&sync) ==
                -SYNC_SUBSECINC_MAX_DELTA);
    TEST_ASSERT(sync_loop_rtc_subsecinc(&sync) ==
                (SYNC_RTCSUBSECINC_NOMINAL -
                 (uint32_t)SYNC_SUBSECINC_MAX_DELTA));

    TEST_ASSERT(sync_loop_init(&sync, false));
    TEST_ASSERT(sync_loop_on_sync_verify(&sync, 0U, 0, &out));
    phase_ticks = 0.0;
    for (t = 0U; t <= 60U; t++)
    {
        uint32_t f;
        double comp_ppm = ((double)sync_loop_subsecinc_offset(&sync) *
                           PPM_SCALE_D) /
                          SUBSECINC_NOMINAL_D;
        if (t > 0U)
        {
            TEST_ASSERT(!sync_loop_tick(&sync, 1U));
            phase_ticks += -((-300.0 + comp_ppm) * 1.0e-6) * RAT_TICKS_PER_SEC;
        }
        for (f = 0U; f < 4U; f++)
        {
            TEST_ASSERT(sync_loop_on_calib(&sync,
                                           0U,
                                           proto_clamp_phase_err_ticks(
                                               (int32_t)llround(phase_ticks)),
                                           &out));
            phase_ticks -= (double)out.phase_corr_ticks;
        }
    }
    TEST_ASSERT(sync_loop_is_locked(&sync));
    TEST_ASSERT(sync_loop_subsecinc_offset(&sync) ==
                SYNC_SUBSECINC_MAX_DELTA);
    TEST_ASSERT(sync_loop_rtc_subsecinc(&sync) ==
                (SYNC_RTCSUBSECINC_NOMINAL +
                 (uint32_t)SYNC_SUBSECINC_MAX_DELTA));
}

/**
 * @brief 用例 6：10 s 保活、> 30 s 超时失锁与 UINT32_MAX 大步长无溢出。
 */
static void test_keepalive_and_timeout(void)
{
    sync_rat_rtc_t sync;
    sync_step_output_t out;

    TEST_ASSERT(sync_loop_init(&sync, false));
    TEST_ASSERT(sync_loop_on_sync_verify(&sync, 0U, 0, &out));
    TEST_ASSERT(!sync_loop_keepalive_due(&sync));

    TEST_ASSERT(!sync_loop_tick(&sync, 9U));
    TEST_ASSERT(!sync_loop_keepalive_due(&sync));
    TEST_ASSERT(!sync_loop_tick(&sync, 1U));
    TEST_ASSERT(sync_loop_keepalive_due(&sync));

    /* 累计满 30 s 仍保持 LOCKED。 */
    TEST_ASSERT(!sync_loop_tick(&sync, 20U));
    TEST_ASSERT(sync_loop_is_locked(&sync));
    TEST_ASSERT(sync_loop_tx_allowed(&sync));
    TEST_ASSERT(sync_loop_bcn_allowed(&sync));

    /* 第 31 s 触发 SYNC_LOST 硬静默。 */
    TEST_ASSERT(sync_loop_tick(&sync, 1U));
    TEST_ASSERT(!sync_loop_is_locked(&sync));
    TEST_ASSERT(!sync_loop_tx_allowed(&sync));
    TEST_ASSERT(!sync_loop_bcn_allowed(&sync));
    TEST_ASSERT(sync_loop_verify_allowed(&sync));
    TEST_ASSERT(sync_loop_level(&sync) == SYNC_LEVEL_UNSYNCED);
    TEST_ASSERT(sync.sync_lost_count == 1U);

    /* 已失锁后继续 tick 不重复触发或计数。 */
    TEST_ASSERT(!sync_loop_tick(&sync, 100U));
    TEST_ASSERT(sync.sync_lost_count == 1U);

    /* 大步长 UINT32_MAX tick 饱和无溢出并安全触发失锁。 */
    TEST_ASSERT(sync_loop_on_sync_verify(&sync, 1U, 100, &out));
    TEST_ASSERT(sync_loop_on_calib(&sync, 1U, 50, &out));
    TEST_ASSERT(sync.win_active);
    TEST_ASSERT(sync_loop_tick(&sync, UINT32_MAX));
    TEST_ASSERT(!sync_loop_is_locked(&sync));
    TEST_ASSERT(sync.sec_since_calib == UINT32_MAX);
    TEST_ASSERT(sync.sync_lost_count == 2U);
}

/**
 * @brief 用例 7：连续 2 帧 |err|>6000 失锁、边界 ±6000 与单帧野值抗扰。
 */
static void test_consec_large_err_and_outlier(void)
{
    sync_rat_rtc_t sync;
    sync_step_output_t out;
    uint32_t t;
    double phase_ticks;
    double comp_ppm;
    double resid_ppm;

    TEST_ASSERT(sync_loop_init(&sync, false));
    TEST_ASSERT(sync_loop_on_sync_verify(&sync, 1U, 0, &out));

    /* 边界 ±6000 ticks 连续多帧绝不触发失锁。 */
    TEST_ASSERT(sync_loop_on_calib(&sync, 1U, 6000, &out));
    TEST_ASSERT(sync_loop_is_locked(&sync));
    TEST_ASSERT(out.phase_corr_ticks == SYNC_FAST_CLAMP_TICKS);
    TEST_ASSERT(sync_loop_on_calib(&sync, 1U, -6000, &out));
    TEST_ASSERT(sync_loop_is_locked(&sync));
    TEST_ASSERT(out.phase_corr_ticks == -SYNC_FAST_CLAMP_TICKS);

    /* 单帧野值 +6001 不失锁，不重置 sec_since_calib；正常帧清除计数。 */
    TEST_ASSERT(!sync_loop_tick(&sync, 12U));
    TEST_ASSERT(sync_loop_on_calib(&sync, 1U, 6001, &out));
    TEST_ASSERT(sync_loop_is_locked(&sync));
    TEST_ASSERT(sync.consec_large_err == 1U);
    TEST_ASSERT(sync.sec_since_calib == 12U);
    TEST_ASSERT(out.phase_corr_ticks == SYNC_FAST_CLAMP_TICKS);

    TEST_ASSERT(sync_loop_on_calib(&sync, 1U, 200, &out));
    TEST_ASSERT(sync_loop_is_locked(&sync));
    TEST_ASSERT(sync.consec_large_err == 0U);
    TEST_ASSERT(sync.sec_since_calib == 0U);

    /* 单帧野值不污染慢环 60 s 拟合精度。 */
    TEST_ASSERT(sync_loop_init(&sync, false));
    TEST_ASSERT(sync_loop_on_sync_verify(&sync, 0U, 0, &out));
    phase_ticks = 0.0;
    for (t = 0U; t <= 60U; t++)
    {
        comp_ppm = ((double)sync_loop_subsecinc_offset(&sync) *
                    PPM_SCALE_D) /
                   SUBSECINC_NOMINAL_D;
        if (t > 0U)
        {
            TEST_ASSERT(!sync_loop_tick(&sync, 1U));
            phase_ticks += -((40.0 + comp_ppm) * 1.0e-6) * RAT_TICKS_PER_SEC;
        }
        if (t == 30U)
        {
            TEST_ASSERT(sync_loop_on_calib(&sync, 0U, 6001, &out));
            phase_ticks -= (double)out.phase_corr_ticks;
        }
        TEST_ASSERT(sync_loop_on_calib(&sync,
                                       0U,
                                       proto_clamp_phase_err_ticks(
                                           (int32_t)llround(phase_ticks)),
                                       &out));
        phase_ticks -= (double)out.phase_corr_ticks;
    }
    comp_ppm = ((double)sync_loop_subsecinc_offset(&sync) *
                PPM_SCALE_D) /
               SUBSECINC_NOMINAL_D;
    resid_ppm = fabs(comp_ppm + 40.0);
    printf("[SIM] %-28s true=%+7.2f ppm comp=%+7.2f ppm resid=%.4f ppm\n",
           "outlier_at_30s_+40ppm",
           40.0,
           comp_ppm,
           resid_ppm);
    TEST_ASSERT(resid_ppm < 0.5);

    /* 连续 2 帧超限（+6001, -6001）立即进入 SYNC_LOST 硬静默。 */
    TEST_ASSERT(sync_loop_on_calib(&sync, 1U, 6001, &out));
    TEST_ASSERT(sync_loop_is_locked(&sync));
    TEST_ASSERT(sync_loop_on_calib(&sync, 1U, -6001, &out));
    TEST_ASSERT(!sync_loop_is_locked(&sync));
    TEST_ASSERT(!sync_loop_tx_allowed(&sync));
    TEST_ASSERT(!sync_loop_bcn_allowed(&sync));
    TEST_ASSERT(out.state_changed);
    TEST_ASSERT(out.phase_corr_ticks == 0);
    TEST_ASSERT(sync_loop_level(&sync) == SYNC_LEVEL_UNSYNCED);

    /* 失锁后须经 SYNC_VERIFY < 3200 方可解锁。 */
    TEST_ASSERT(sync_loop_on_calib(&sync, 1U, 0, &out));
    TEST_ASSERT(!sync_loop_is_locked(&sync));
    TEST_ASSERT(sync_loop_on_sync_verify(&sync, 1U, 1000, &out));
    TEST_ASSERT(sync_loop_is_locked(&sync));
}

/**
 * @brief 用例 8：旁路切换父节点时时钟树层级自动跟随且保持锁定。
 */
static void test_father_level_follow(void)
{
    sync_rat_rtc_t sync;
    sync_step_output_t out;

    TEST_ASSERT(sync_loop_init(&sync, false));
    TEST_ASSERT(sync_loop_on_sync_verify(&sync, 3U, 100, &out));
    TEST_ASSERT(sync_loop_is_locked(&sync));
    TEST_ASSERT(sync_loop_level(&sync) == 4U);

    /* 旁路切换至父 C（level=2），本机层级自动更新为 3 且保持锁定。 */
    TEST_ASSERT(sync_loop_on_calib(&sync, 2U, -50, &out));
    TEST_ASSERT(sync_loop_is_locked(&sync));
    TEST_ASSERT(sync_loop_level(&sync) == 3U);
    TEST_ASSERT(!out.state_changed);
}

int main(void)
{
    test_budget_guards_and_wrap();
    test_root_and_cold_start();
    test_lost_unlock_boundary();
    test_fast_loop_damping_and_clamp();
    test_slow_loop_closed_sim_and_clamp();
    test_keepalive_and_timeout();
    test_consec_large_err_and_outlier();
    test_father_level_follow();
    printf("sync_rat_rtc_test: ALL PASS\n");
    return 0;
}
