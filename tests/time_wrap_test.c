#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "time_wrap.h"

#define ARRAY_COUNT(array) (sizeof(array) / sizeof((array)[0]))

#define WRAP_TARGET_COUNT 1000U
#define SLOT_PERIOD_30MS_TICKS 120000U
#define SLOT_ACK_TIMEOUT_3MS_TICKS 12000U
#define HALF_RANGE_TICKS 0x7FFFFFFFU

static void require(bool condition, const char *message)
{
    if (!condition)
    {
        (void)fprintf(stderr, "time_wrap_test: FAIL: %s\n", message);
        exit(EXIT_FAILURE);
    }
}

static void test_spec_wrap_acceptance(void)
{
    const uint32_t start = 0xFFFFFFF0U;
    const uint32_t target = start + 32U;
    uint32_t step;
    bool saw_zero = false;
    bool saw_exact_target = false;

    require(target == 0x00000010U, "target must wrap to 0x00000010U");

    for (step = 0U; step <= 48U; step++)
    {
        const uint32_t now = start + step;
        const int32_t diff = TIME_DIFF(now, target);
        const bool after_eq = TIME_AFTER_EQ(now, target);
        const bool before = TIME_BEFORE(now, target);
        const uint32_t elapsed = TIME_ELAPSED(now, start);

        require(elapsed == step, "TIME_ELAPSED mismatch across zero");
        require(diff == ((int32_t)step - 32), "TIME_DIFF mismatch across zero");
        require(before == !after_eq, "TIME_BEFORE must negate TIME_AFTER_EQ");

        if (now == 0x00000000U)
        {
            saw_zero = true;
            require(!after_eq, "TIME_AFTER_EQ must be false at 0x00000000U");
            require(before, "TIME_BEFORE must be true at 0x00000000U");
        }

        if (step < 32U)
        {
            require(!after_eq, "TIME_AFTER_EQ must be false before target");
            require(before, "TIME_BEFORE must be true before target");
        }
        else if (step == 32U)
        {
            saw_exact_target = true;
            require(now == 0x00000010U, "exact transition tick must be 0x10");
            require(diff == 0, "TIME_DIFF must be 0 at exact target");
            require(after_eq, "TIME_AFTER_EQ must be true at exact target");
            require(!before, "TIME_BEFORE must be false at exact target");
        }
        else
        {
            require(after_eq, "TIME_AFTER_EQ must be true after target");
            require(!before, "TIME_BEFORE must be false after target");
        }
    }

    require(saw_zero, "test must visit 0x00000000U");
    require(saw_exact_target, "test must visit exact target 0x00000010U");
}

static void run_continuous_slot_wrap_test(uint32_t slot_ticks,
                                          uint32_t min_wraps,
                                          uint32_t late_offset)
{
    uint32_t now = 0xFFFFFF00U;
    uint32_t deadline = now + slot_ticks;
    uint64_t expected_now = (uint64_t)now;
    uint64_t expected_deadline = (uint64_t)now + (uint64_t)slot_ticks;
    uint32_t wraps = 0U;

    while (wraps < min_wraps)
    {
        const uint32_t prev_now = now;
        const uint32_t early_now = deadline - 1U;
        const uint32_t late_now = deadline + late_offset;

        require(TIME_BEFORE(early_now, deadline),
                "deadline - 1 must be before deadline");
        require(!TIME_AFTER_EQ(early_now, deadline),
                "deadline - 1 must not satisfy TIME_AFTER_EQ");
        require(TIME_DIFF(early_now, deadline) == -1,
                "TIME_DIFF(deadline - 1, deadline) must be -1");

        require(TIME_AFTER_EQ(deadline, deadline),
                "deadline must satisfy TIME_AFTER_EQ with itself");
        require(!TIME_BEFORE(deadline, deadline),
                "deadline must not be before itself");
        require(TIME_DIFF(deadline, deadline) == 0,
                "TIME_DIFF(deadline, deadline) must be 0");

        require(TIME_AFTER_EQ(late_now, deadline),
                "late tick must satisfy TIME_AFTER_EQ");
        require(!TIME_BEFORE(late_now, deadline),
                "late tick must not be before deadline");
        require(TIME_DIFF(late_now, deadline) == (int32_t)late_offset,
                "TIME_DIFF at late tick mismatch");
        require(TIME_ELAPSED(late_now, prev_now) == (slot_ticks + late_offset),
                "TIME_ELAPSED mismatch on slot step");

        now = deadline;
        deadline += slot_ticks;
        expected_now = expected_deadline;
        expected_deadline += (uint64_t)slot_ticks;

        require(now == (uint32_t)expected_now, "cumulative now drift detected");
        require(deadline == (uint32_t)expected_deadline,
                "cumulative deadline drift detected");

        if (now < prev_now)
        {
            wraps++;
        }
    }

    require(wraps >= min_wraps, "did not reach required wrap count");
}

static void run_small_step_wrap_stress(uint32_t step_ticks, uint32_t min_wraps)
{
    uint32_t wrap_idx;
    uint32_t wraps = 0U;

    for (wrap_idx = 0U; wrap_idx < min_wraps; wrap_idx++)
    {
        /* 每次从零点前偏移不同相位起跳，确保跨零余数遍历多种边界。 */
        const uint32_t start = 0xFFFFFF00U + (wrap_idx % 256U);
        const uint32_t prev_slot = start;
        uint32_t now = prev_slot;
        uint32_t deadline = prev_slot + step_ticks;
        uint32_t substeps = 0U;
        bool wrapped_this_round = false;

        while (!wrapped_this_round)
        {
            const uint32_t prev_now = now;

            require(TIME_BEFORE(now, deadline),
                    "small-step slot must start before deadline");
            require(!TIME_AFTER_EQ(now, deadline),
                    "small-step slot must not expire early");
            require(TIME_ELAPSED(deadline, now) == step_ticks,
                    "small-step TIME_ELAPSED mismatch");
            require(TIME_DIFF(deadline, now) == (int32_t)step_ticks,
                    "small-step TIME_DIFF mismatch");

            now = deadline;
            deadline += step_ticks;
            substeps++;

            require(TIME_ELAPSED(now, prev_slot) == (substeps * step_ticks),
                    "small-step cumulative elapsed drift detected");

            if (now < prev_now)
            {
                wrapped_this_round = true;
                wraps++;
            }
        }
    }

    require(wraps == min_wraps, "small-step wrap count mismatch");
}

static void test_wrap_stress_1000x(void)
{
    /* 120000 ticks = 30 ms（4 MHz RAT）；连续跨零 1000 次校验无累计漂移。 */
    run_continuous_slot_wrap_test(SLOT_PERIOD_30MS_TICKS,
                                  WRAP_TARGET_COUNT,
                                  17U);

    /* 大素数步长连续跨零 1000 次，避免周期与 2^32 对齐。 */
    run_continuous_slot_wrap_test(0x04000013U, WRAP_TARGET_COUNT, 12345U);

    /* 接近半量程的大步长连续跨零 1000 次，检验极端间隔边界。 */
    run_continuous_slot_wrap_test(0x3FFFFFFFU, WRAP_TARGET_COUNT, 1U);

    /* 小步长（含素数与 1 tick）跨零 1000 次，覆盖不同相位余数。 */
    run_small_step_wrap_stress(997U, WRAP_TARGET_COUNT);
    run_small_step_wrap_stress(37U, WRAP_TARGET_COUNT);
    run_small_step_wrap_stress(1U, WRAP_TARGET_COUNT);
}

static void test_boundaries_and_expressions(void)
{
    static const uint32_t bases[] = {
        0x00000000U,
        0x00000001U,
        0x7FFFFFFFU,
        0x80000000U,
        0xFFFFFF00U,
        0xFFFFFFFFU
    };
    size_t i;

    for (i = 0U; i < ARRAY_COUNT(bases); i++)
    {
        const uint32_t base = bases[i];
        const uint32_t ahead = base + HALF_RANGE_TICKS;
        const uint32_t behind = base - HALF_RANGE_TICKS;

        require(TIME_DIFF(base, base) == 0, "equal timestamps diff must be 0");
        require(TIME_AFTER_EQ(base, base), "equal timestamps AFTER_EQ must pass");
        require(!TIME_BEFORE(base, base), "equal timestamps BEFORE must fail");
        require(TIME_ELAPSED(base, base) == 0U, "equal elapsed must be 0");

        require(TIME_DIFF(ahead, base) == INT32_MAX,
                "half-range ahead diff must equal INT32_MAX");
        require(TIME_AFTER_EQ(ahead, base),
                "half-range ahead must satisfy TIME_AFTER_EQ");
        require(!TIME_BEFORE(ahead, base),
                "half-range ahead must not be TIME_BEFORE");
        require(TIME_ELAPSED(ahead, base) == HALF_RANGE_TICKS,
                "half-range ahead elapsed mismatch");

        require(TIME_DIFF(behind, base) == -INT32_MAX,
                "half-range behind diff must equal -INT32_MAX");
        require(!TIME_AFTER_EQ(behind, base),
                "half-range behind must not satisfy TIME_AFTER_EQ");
        require(TIME_BEFORE(behind, base),
                "half-range behind must be TIME_BEFORE");
        require(TIME_ELAPSED(base, behind) == HALF_RANGE_TICKS,
                "half-range behind elapsed mismatch");
    }

    /* 校验宏参数包含低优先级运算时仍保持正确求值顺序。 */
    require(TIME_DIFF(0x00000000U + 10U, 0xFFFFFFF0U + 10U) == 16,
            "TIME_DIFF macro precedence safety failed");
    require(TIME_AFTER_EQ(0x00000010U | 0x01U, 0xFFFFFFF0U & 0xFFFFFFFFU),
            "TIME_AFTER_EQ macro precedence safety failed");
    require(TIME_BEFORE(0xFFFFFFF0U & 0xFFFFFFFFU, 0x00000010U | 0x01U),
            "TIME_BEFORE macro precedence safety failed");
    require(TIME_ELAPSED(0x00000005U + 2U, 0xFFFFFFFBU - 1U) == 13U,
            "TIME_ELAPSED macro precedence safety failed");
}

static void test_ack_timeout_across_zero(void)
{
    const uint32_t tx_done = 0xFFFFE000U;
    const uint32_t deadline = tx_done + SLOT_ACK_TIMEOUT_3MS_TICKS;
    static const uint32_t pre_timeout_ticks[] = {
        0xFFFFE000U,
        0xFFFFF000U,
        0xFFFFFFFFU,
        0x00000000U,
        0x00000EDFU
    };
    size_t i;

    require(deadline == 0x00000EE0U, "ACK deadline wrap calculation mismatch");

    for (i = 0U; i < ARRAY_COUNT(pre_timeout_ticks); i++)
    {
        const uint32_t now = pre_timeout_ticks[i];

        require(TIME_ELAPSED(now, tx_done) < SLOT_ACK_TIMEOUT_3MS_TICKS,
                "ACK elapsed must remain below timeout before deadline");
        require(TIME_BEFORE(now, deadline),
                "ACK poll must be before deadline");
        require(!TIME_AFTER_EQ(now, deadline),
                "ACK timeout must not trigger before deadline");
    }

    require(TIME_ELAPSED(deadline, tx_done) == SLOT_ACK_TIMEOUT_3MS_TICKS,
            "ACK elapsed must equal timeout at deadline");
    require(TIME_AFTER_EQ(deadline, deadline),
            "ACK timeout must trigger at exact deadline");
    require(!TIME_BEFORE(deadline, deadline),
            "ACK poll must not be before exact deadline");

    require(TIME_ELAPSED(0x00001000U, tx_done) > SLOT_ACK_TIMEOUT_3MS_TICKS,
            "ACK elapsed must exceed timeout after deadline");
    require(TIME_AFTER_EQ(0x00001000U, deadline),
            "ACK timeout must stay asserted after deadline");
    require(!TIME_BEFORE(0x00001000U, deadline),
            "ACK poll must not be before deadline after expiry");
}

int main(void)
{
    test_spec_wrap_acceptance();
    test_wrap_stress_1000x();
    test_boundaries_and_expressions();
    test_ack_timeout_across_zero();
    (void)puts("time_wrap_test: PASS");
    return EXIT_SUCCESS;
}
