#include <limits.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <ti/devices/DeviceFamily.h>
#include DeviceFamily_constructPath(inc/hw_types.h)
#include DeviceFamily_constructPath(inc/hw_memmap.h)
#include DeviceFamily_constructPath(inc/hw_aux_wuc.h)
#include DeviceFamily_constructPath(driverlib/aon_rtc.h)
#include DeviceFamily_constructPath(driverlib/aon_wuc.h)
#include DeviceFamily_constructPath(driverlib/sys_ctrl.h)
#include DeviceFamily_constructPath(driverlib/ccfgread.h)
#include <ti/drivers/dpl/HwiP.h>

#include "rtc_subsecinc.h"
#include "sync_rat_rtc.h"

#define TEST_ASSERT(cond)                                                      \
    do                                                                         \
    {                                                                          \
        if (!(cond))                                                           \
        {                                                                      \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);    \
            exit(1);                                                           \
        }                                                                      \
    } while (0)

#define SIM_WRITE_LOG_CAP 32U

typedef enum
{
    SIM_ACC_NONE = 0U,
    SIM_ACC_INC0 = 1U,
    SIM_ACC_INC1 = 2U,
    SIM_ACC_CTL = 3U
} sim_access_t;

typedef enum
{
    SIM_EV_INC0 = 1U,
    SIM_EV_INC1 = 2U,
    SIM_EV_CTL_SET = 3U,
    SIM_EV_CTL_CLR = 4U
} sim_event_kind_t;

typedef struct
{
    sim_event_kind_t kind;
    uint32_t value;
} sim_event_t;

typedef struct
{
    volatile uint32_t reg_inc0;
    volatile uint32_t reg_inc1;
    volatile uint32_t reg_ctl;
    sim_access_t last_access;

    uint32_t hw_req;
    bool hw_ack;
    uint8_t ack_pending_edge;                                                  /* 0=无, 1=上升, 2=下降 */
    uint32_t ack_countdown;
    uint32_t ack_rise_delay;
    uint32_t ack_fall_delay;
    bool ack_stuck_low;
    bool ack_stuck_high;

    bool inc0_written_since_req;
    bool inc1_written_since_req;
    bool has_pending_val;
    uint32_t pending_val;
    uint32_t aon_rtc_subsecinc;
    uint64_t aon_rtc_64;
    bool corrupt_readback;

    bool aux_powered;
    bool aux_stuck_off;
    bool aux_wakeup_requested;
    uint32_t aux_wakeup_calls;
    uint32_t aux_last_wakeup_mode;
    uint32_t aux_power_delay;

    uint32_t ccfg_sclk_lf_option;
    uint32_t aon_sync_count;

    uint32_t hwip_disable_count;
    uint32_t hwip_restore_count;
    uint32_t hwip_nesting;
    uintptr_t hwip_next_key;
    uintptr_t hwip_key_stack[8];

    uint32_t total_aux_writes;
    uint32_t inc0_writes;
    uint32_t inc1_writes;
    uint32_t ctl_set_writes;
    uint32_t ctl_clr_writes;
    bool bad_handshake_detected;
    bool bad_write_order_detected;
    bool aux_access_while_off_detected;

    sim_event_t write_log[SIM_WRITE_LOG_CAP];
    uint32_t write_log_len;
} sim_hw_t;

static sim_hw_t s_sim;

static void sim_reset(void)
{
    memset(&s_sim, 0, sizeof(s_sim));
    s_sim.aon_rtc_subsecinc = RTC_SUBSECINC_NOMINAL;
    s_sim.aon_rtc_64 = 0x000000123456789BULL;
    s_sim.aux_powered = true;
    s_sim.ccfg_sclk_lf_option = CCFGREAD_SCLK_LF_OPTION_XOSC_LF;
    s_sim.hwip_next_key = (uintptr_t)0x1001U;
    rtc_subsecinc_reset_stats();
}

static void sim_log_event(sim_event_kind_t kind, uint32_t value)
{
    if (s_sim.write_log_len < SIM_WRITE_LOG_CAP)
    {
        s_sim.write_log[s_sim.write_log_len].kind = kind;
        s_sim.write_log[s_sim.write_log_len].value = value;
        s_sim.write_log_len++;
    }
}

static void sim_process_pending(void)
{
    uint32_t new_req;

    if (s_sim.last_access == SIM_ACC_INC0)
    {
        s_sim.inc0_writes++;
        s_sim.total_aux_writes++;
        s_sim.inc0_written_since_req = true;
        sim_log_event(SIM_EV_INC0, s_sim.reg_inc0);
    }
    else if (s_sim.last_access == SIM_ACC_INC1)
    {
        s_sim.inc1_writes++;
        s_sim.total_aux_writes++;
        s_sim.inc1_written_since_req = true;
        sim_log_event(SIM_EV_INC1, s_sim.reg_inc1);
    }
    else if (s_sim.last_access == SIM_ACC_CTL)
    {
        new_req = s_sim.reg_ctl & AUX_WUC_RTCSUBSECINCCTL_UPD_REQ;
        if (new_req != s_sim.hw_req)
        {
            if (((s_sim.hw_req != 0U) != s_sim.hw_ack))
            {
                s_sim.bad_handshake_detected = true;
            }

            if (new_req != 0U)
            {
                if ((!s_sim.inc0_written_since_req) ||
                    (!s_sim.inc1_written_since_req))
                {
                    s_sim.bad_write_order_detected = true;
                }
                s_sim.pending_val =
                    ((s_sim.reg_inc1 & AUX_WUC_RTCSUBSECINC1_INC23_16_M) << 16U)
                    | (s_sim.reg_inc0 & AUX_WUC_RTCSUBSECINC0_INC15_0_M);
                s_sim.has_pending_val = true;
                s_sim.inc0_written_since_req = false;
                s_sim.inc1_written_since_req = false;
                s_sim.hw_req = 1U;
                s_sim.ack_pending_edge = 1U;
                s_sim.ack_countdown = s_sim.ack_stuck_low ?
                    0U : s_sim.ack_rise_delay;
                s_sim.ctl_set_writes++;
                s_sim.total_aux_writes++;
                sim_log_event(SIM_EV_CTL_SET, AUX_WUC_RTCSUBSECINCCTL_UPD_REQ);
            }
            else
            {
                s_sim.hw_req = 0U;
                s_sim.ack_pending_edge = 2U;
                s_sim.ack_countdown = s_sim.ack_stuck_high ?
                    0U : s_sim.ack_fall_delay;
                s_sim.ctl_clr_writes++;
                s_sim.total_aux_writes++;
                sim_log_event(SIM_EV_CTL_CLR, 0U);
            }
        }
    }

    s_sim.last_access = SIM_ACC_NONE;
}

static void sim_advance_ack(void)
{
    if ((s_sim.ack_pending_edge == 1U) && (!s_sim.ack_stuck_low))
    {
        if (s_sim.ack_countdown > 0U)
        {
            s_sim.ack_countdown--;
        }
        if (s_sim.ack_countdown == 0U)
        {
            s_sim.hw_ack = true;
            s_sim.ack_pending_edge = 0U;
            if (s_sim.has_pending_val)
            {
                s_sim.aon_rtc_subsecinc = s_sim.corrupt_readback ?
                    (s_sim.pending_val ^ 0x01UL) : s_sim.pending_val;
                s_sim.has_pending_val = false;
            }
        }
    }
    else if ((s_sim.ack_pending_edge == 2U) && (!s_sim.ack_stuck_high))
    {
        if (s_sim.ack_countdown > 0U)
        {
            s_sim.ack_countdown--;
        }
        if (s_sim.ack_countdown == 0U)
        {
            s_sim.hw_ack = false;
            s_sim.ack_pending_edge = 0U;
        }
    }
}

volatile uint32_t *test_hwreg_resolve(uint32_t addr)
{
    sim_process_pending();

    if (!s_sim.aux_powered)
    {
        s_sim.aux_access_while_off_detected = true;
    }

    if (addr == (AUX_WUC_BASE + AUX_WUC_O_RTCSUBSECINC0))
    {
        s_sim.last_access = SIM_ACC_INC0;
        return &s_sim.reg_inc0;
    }
    if (addr == (AUX_WUC_BASE + AUX_WUC_O_RTCSUBSECINC1))
    {
        s_sim.last_access = SIM_ACC_INC1;
        return &s_sim.reg_inc1;
    }
    if (addr == (AUX_WUC_BASE + AUX_WUC_O_RTCSUBSECINCCTL))
    {
        sim_advance_ack();
        s_sim.reg_ctl = s_sim.hw_req |
            (s_sim.hw_ack ? AUX_WUC_RTCSUBSECINCCTL_UPD_ACK : 0U);
        s_sim.last_access = SIM_ACC_CTL;
        return &s_sim.reg_ctl;
    }

    fprintf(stderr, "FAIL: unexpected HWREG address 0x%08lX\n",
            (unsigned long)addr);
    exit(1);
}

uint32_t AONRTCSubSecIncrGet(void)
{
    sim_process_pending();
    return s_sim.aon_rtc_subsecinc;
}

uint64_t AONRTCCurrent64BitValueGet(void)
{
    sim_process_pending();
    return s_sim.aon_rtc_64;
}

void AONWUCAuxWakeupEvent(uint32_t ui32Mode)
{
    sim_process_pending();
    s_sim.aux_wakeup_calls++;
    s_sim.aux_last_wakeup_mode = ui32Mode;
    if (ui32Mode == AONWUC_AUX_WAKEUP)
    {
        s_sim.aux_wakeup_requested = true;
    }
}

uint32_t AONWUCPowerStatusGet(void)
{
    sim_process_pending();
    if ((!s_sim.aux_powered) && s_sim.aux_wakeup_requested &&
        (!s_sim.aux_stuck_off))
    {
        if (s_sim.aux_power_delay > 0U)
        {
            s_sim.aux_power_delay--;
        }
        if (s_sim.aux_power_delay == 0U)
        {
            s_sim.aux_powered = true;
        }
    }
    return s_sim.aux_powered ? AONWUC_AUX_POWER_ON : 0U;
}

void SysCtrlAonSync(void)
{
    sim_process_pending();
    s_sim.aon_sync_count++;
}

uint32_t CCFGRead_SCLK_LF_OPTION(void)
{
    return s_sim.ccfg_sclk_lf_option;
}

uintptr_t HwiP_disable(void)
{
    uintptr_t key;

    sim_process_pending();
    TEST_ASSERT(s_sim.hwip_nesting < 8U);
    key = s_sim.hwip_next_key++;
    s_sim.hwip_key_stack[s_sim.hwip_nesting++] = key;
    s_sim.hwip_disable_count++;
    return key;
}

void HwiP_restore(uintptr_t key)
{
    sim_process_pending();
    TEST_ASSERT(s_sim.hwip_nesting > 0U);
    TEST_ASSERT(s_sim.hwip_key_stack[s_sim.hwip_nesting - 1U] == key);
    s_sim.hwip_nesting--;
    s_sim.hwip_restore_count++;
}

static void assert_hw_invariants(void)
{
    sim_process_pending();
    TEST_ASSERT(!s_sim.bad_handshake_detected);
    TEST_ASSERT(!s_sim.bad_write_order_detected);
    TEST_ASSERT(!s_sim.aux_access_while_off_detected);
    TEST_ASSERT(s_sim.hwip_nesting == 0U);
    TEST_ASSERT(s_sim.hwip_disable_count == s_sim.hwip_restore_count);
}

static void test_basic_queries_and_boundaries(void)
{
    sim_reset();

    TEST_ASSERT(rtc_subsecinc_read() == RTC_SUBSECINC_NOMINAL);
    s_sim.aon_rtc_subsecinc = 0xAA800123UL;
    TEST_ASSERT(rtc_subsecinc_read() == 0x00800123UL);

    TEST_ASSERT(rtc_subsecinc_read_aon_rtc_64() == 0x000000123456789BULL);

    TEST_ASSERT(rtc_subsecinc_is_valid(RTC_SUBSECINC_MIN));
    TEST_ASSERT(rtc_subsecinc_is_valid(RTC_SUBSECINC_NOMINAL));
    TEST_ASSERT(rtc_subsecinc_is_valid(RTC_SUBSECINC_MAX));
    TEST_ASSERT(!rtc_subsecinc_is_valid(RTC_SUBSECINC_MIN - 1U));
    TEST_ASSERT(!rtc_subsecinc_is_valid(RTC_SUBSECINC_MAX + 1U));
    TEST_ASSERT(!rtc_subsecinc_is_valid(0U));
    TEST_ASSERT(!rtc_subsecinc_is_valid(0xFFFFFFFFUL));

    s_sim.ccfg_sclk_lf_option = CCFGREAD_SCLK_LF_OPTION_XOSC_LF;
    TEST_ASSERT(rtc_subsecinc_is_xosc_lf());
    s_sim.ccfg_sclk_lf_option = CCFGREAD_SCLK_LF_OPTION_RCOSC_LF;
    TEST_ASSERT(!rtc_subsecinc_is_xosc_lf());
    s_sim.ccfg_sclk_lf_option = CCFGREAD_SCLK_LF_OPTION_XOSC_HF_DLF;
    TEST_ASSERT(!rtc_subsecinc_is_xosc_lf());
    s_sim.ccfg_sclk_lf_option = CCFGREAD_SCLK_LF_OPTION_EXTERNAL_LF;
    TEST_ASSERT(!rtc_subsecinc_is_xosc_lf());

    rtc_subsecinc_get_stats(NULL);
    assert_hw_invariants();
}

static void test_normal_trim_and_ordering(void)
{
    rtc_subsecinc_stats_t stats;

    sim_reset();
    s_sim.ack_rise_delay = 4U;
    s_sim.ack_fall_delay = 3U;

    TEST_ASSERT(rtc_subsecinc_apply_offset(839) == RTC_SUBSECINC_OK);
    assert_hw_invariants();
    TEST_ASSERT(s_sim.aon_rtc_subsecinc == 0x00800347UL);
    TEST_ASSERT(s_sim.aon_sync_count >= 1U);
    TEST_ASSERT(s_sim.write_log_len == 4U);
    TEST_ASSERT(s_sim.write_log[0].kind == SIM_EV_INC0);
    TEST_ASSERT(s_sim.write_log[0].value == 0x0347UL);
    TEST_ASSERT(s_sim.write_log[1].kind == SIM_EV_INC1);
    TEST_ASSERT(s_sim.write_log[1].value == 0x0080UL);
    TEST_ASSERT(s_sim.write_log[2].kind == SIM_EV_CTL_SET);
    TEST_ASSERT(s_sim.write_log[3].kind == SIM_EV_CTL_CLR);

    TEST_ASSERT(rtc_subsecinc_apply_offset(-839) == RTC_SUBSECINC_OK);
    TEST_ASSERT(s_sim.aon_rtc_subsecinc == 0x007FFCB9UL);

    TEST_ASSERT(rtc_subsecinc_apply_offset(1678) == RTC_SUBSECINC_OK);
    TEST_ASSERT(s_sim.aon_rtc_subsecinc == RTC_SUBSECINC_MAX);

    TEST_ASSERT(rtc_subsecinc_apply_offset(-1678) == RTC_SUBSECINC_OK);
    TEST_ASSERT(s_sim.aon_rtc_subsecinc == RTC_SUBSECINC_MIN);

    TEST_ASSERT(rtc_subsecinc_reset_nominal() == RTC_SUBSECINC_OK);
    TEST_ASSERT(s_sim.aon_rtc_subsecinc == RTC_SUBSECINC_NOMINAL);

    rtc_subsecinc_get_stats(&stats);
    TEST_ASSERT(stats.apply_count == 5U);
    TEST_ASSERT(stats.noop_count == 0U);
    TEST_ASSERT(stats.range_reject_count == 0U);
    TEST_ASSERT(stats.aux_timeout_count == 0U);
    TEST_ASSERT(stats.ack_timeout_count == 0U);
    TEST_ASSERT(stats.verify_fail_count == 0U);
    TEST_ASSERT(stats.last_applied == RTC_SUBSECINC_NOMINAL);
    TEST_ASSERT(stats.last_readback == RTC_SUBSECINC_NOMINAL);
    assert_hw_invariants();
}

static void test_noop_skip(void)
{
    rtc_subsecinc_stats_t stats;

    sim_reset();
    s_sim.aon_rtc_subsecinc = 0x55800000UL;

    TEST_ASSERT(rtc_subsecinc_apply(RTC_SUBSECINC_NOMINAL) == RTC_SUBSECINC_OK);
    assert_hw_invariants();
    TEST_ASSERT(s_sim.total_aux_writes == 0U);
    TEST_ASSERT(s_sim.aon_sync_count == 0U);

    rtc_subsecinc_get_stats(&stats);
    TEST_ASSERT(stats.apply_count == 0U);
    TEST_ASSERT(stats.noop_count == 1U);
    TEST_ASSERT(stats.last_readback == RTC_SUBSECINC_NOMINAL);
}

static void test_range_rejection(void)
{
    rtc_subsecinc_stats_t stats;

    sim_reset();

    TEST_ASSERT(rtc_subsecinc_apply(RTC_SUBSECINC_MIN - 1U) ==
                RTC_SUBSECINC_ERR_RANGE);
    TEST_ASSERT(rtc_subsecinc_apply(RTC_SUBSECINC_MAX + 1U) ==
                RTC_SUBSECINC_ERR_RANGE);
    TEST_ASSERT(rtc_subsecinc_apply(0U) == RTC_SUBSECINC_ERR_RANGE);
    TEST_ASSERT(rtc_subsecinc_apply(0xFFFFFFFFUL) == RTC_SUBSECINC_ERR_RANGE);
    TEST_ASSERT(rtc_subsecinc_apply_offset(1679) == RTC_SUBSECINC_ERR_RANGE);
    TEST_ASSERT(rtc_subsecinc_apply_offset(-1679) == RTC_SUBSECINC_ERR_RANGE);
    TEST_ASSERT(rtc_subsecinc_apply_offset(INT32_MIN) ==
                RTC_SUBSECINC_ERR_RANGE);
    TEST_ASSERT(rtc_subsecinc_apply_offset(INT32_MAX) ==
                RTC_SUBSECINC_ERR_RANGE);

    TEST_ASSERT(s_sim.total_aux_writes == 0U);
    TEST_ASSERT(s_sim.hwip_disable_count == 0U);
    TEST_ASSERT(s_sim.hwip_restore_count == 0U);
    TEST_ASSERT(s_sim.aon_rtc_subsecinc == RTC_SUBSECINC_NOMINAL);

    rtc_subsecinc_get_stats(&stats);
    TEST_ASSERT(stats.range_reject_count == 8U);
    TEST_ASSERT(stats.apply_count == 0U);
    assert_hw_invariants();
}

static void test_aux_power_recovery_and_timeout(void)
{
    rtc_subsecinc_stats_t stats;

    /* 场景 A：AUX 初始掉电，唤醒后第 5 次轮询上电并成功完成更新。 */
    sim_reset();
    s_sim.aux_powered = false;
    s_sim.aux_power_delay = 5U;
    s_sim.ack_rise_delay = 2U;
    s_sim.ack_fall_delay = 2U;

    TEST_ASSERT(rtc_subsecinc_apply_offset(100) == RTC_SUBSECINC_OK);
    assert_hw_invariants();
    TEST_ASSERT(s_sim.aux_wakeup_calls == 1U);
    TEST_ASSERT(s_sim.aux_last_wakeup_mode == AONWUC_AUX_WAKEUP);
    TEST_ASSERT(s_sim.aon_sync_count >= 2U);
    TEST_ASSERT(s_sim.aon_rtc_subsecinc == (RTC_SUBSECINC_NOMINAL + 100U));

    rtc_subsecinc_get_stats(&stats);
    TEST_ASSERT(stats.apply_count == 1U);
    TEST_ASSERT(stats.aux_timeout_count == 0U);

    /* 场景 B：AUX 卡死不上电，应有界超时并恢复中断。 */
    sim_reset();
    s_sim.aux_powered = false;
    s_sim.aux_stuck_off = true;

    TEST_ASSERT(rtc_subsecinc_apply_offset(100) ==
                RTC_SUBSECINC_ERR_AUX_TIMEOUT);
    assert_hw_invariants();
    TEST_ASSERT(s_sim.aux_wakeup_calls == 1U);
    TEST_ASSERT(s_sim.total_aux_writes == 0U);

    rtc_subsecinc_get_stats(&stats);
    TEST_ASSERT(stats.aux_timeout_count == 1U);
    TEST_ASSERT(stats.apply_count == 0U);
}

static void test_stale_handshake_recovery(void)
{
    rtc_subsecinc_stats_t stats;

    /* 场景 A：遗留 UPD_REQ=1, UPD_ACK=0，须先等 ACK 拉高再清零并等拉低。 */
    sim_reset();
    s_sim.hw_req = 1U;
    s_sim.hw_ack = false;
    s_sim.ack_pending_edge = 1U;
    s_sim.ack_countdown = 3U;
    s_sim.ack_rise_delay = 2U;
    s_sim.ack_fall_delay = 2U;

    TEST_ASSERT(rtc_subsecinc_apply_offset(250) == RTC_SUBSECINC_OK);
    assert_hw_invariants();
    TEST_ASSERT(s_sim.aon_rtc_subsecinc == (RTC_SUBSECINC_NOMINAL + 250U));
    TEST_ASSERT(s_sim.write_log_len == 5U);
    TEST_ASSERT(s_sim.write_log[0].kind == SIM_EV_CTL_CLR);
    TEST_ASSERT(s_sim.write_log[1].kind == SIM_EV_INC0);
    TEST_ASSERT(s_sim.write_log[2].kind == SIM_EV_INC1);
    TEST_ASSERT(s_sim.write_log[3].kind == SIM_EV_CTL_SET);
    TEST_ASSERT(s_sim.write_log[4].kind == SIM_EV_CTL_CLR);

    /* 场景 B：遗留 UPD_REQ=0, UPD_ACK=1，须先等 ACK 拉低再写入新值。 */
    sim_reset();
    s_sim.hw_req = 0U;
    s_sim.hw_ack = true;
    s_sim.ack_pending_edge = 2U;
    s_sim.ack_countdown = 4U;
    s_sim.ack_rise_delay = 2U;
    s_sim.ack_fall_delay = 2U;

    TEST_ASSERT(rtc_subsecinc_apply_offset(-250) == RTC_SUBSECINC_OK);
    assert_hw_invariants();
    TEST_ASSERT(s_sim.aon_rtc_subsecinc == (RTC_SUBSECINC_NOMINAL - 250U));
    TEST_ASSERT(s_sim.write_log_len == 4U);
    TEST_ASSERT(s_sim.write_log[0].kind == SIM_EV_INC0);
    TEST_ASSERT(s_sim.write_log[1].kind == SIM_EV_INC1);
    TEST_ASSERT(s_sim.write_log[2].kind == SIM_EV_CTL_SET);
    TEST_ASSERT(s_sim.write_log[3].kind == SIM_EV_CTL_CLR);

    rtc_subsecinc_get_stats(&stats);
    TEST_ASSERT(stats.apply_count == 1U);
    TEST_ASSERT(stats.ack_timeout_count == 0U);
}

static void test_fault_injection(void)
{
    rtc_subsecinc_stats_t stats;

    /* 故障 1：UPD_ACK 上升沿卡死为 0。 */
    sim_reset();
    s_sim.ack_stuck_low = true;
    TEST_ASSERT(rtc_subsecinc_apply_offset(50) ==
                RTC_SUBSECINC_ERR_ACK_TIMEOUT);
    assert_hw_invariants();
    rtc_subsecinc_get_stats(&stats);
    TEST_ASSERT(stats.ack_timeout_count == 1U);

    /* 故障 2：UPD_ACK 下降沿卡死为 1。 */
    sim_reset();
    s_sim.ack_rise_delay = 1U;
    s_sim.ack_stuck_high = true;
    TEST_ASSERT(rtc_subsecinc_apply_offset(50) ==
                RTC_SUBSECINC_ERR_ACK_TIMEOUT);
    assert_hw_invariants();
    rtc_subsecinc_get_stats(&stats);
    TEST_ASSERT(stats.ack_timeout_count == 1U);

    /* 故障 3：AON_RTC:SUBSECINC 回读值被篡改导致校验失败。 */
    sim_reset();
    s_sim.ack_rise_delay = 1U;
    s_sim.ack_fall_delay = 1U;
    s_sim.corrupt_readback = true;
    TEST_ASSERT(rtc_subsecinc_apply_offset(50) == RTC_SUBSECINC_ERR_VERIFY);
    assert_hw_invariants();
    rtc_subsecinc_get_stats(&stats);
    TEST_ASSERT(stats.verify_fail_count == 1U);
    TEST_ASSERT(stats.apply_count == 0U);
    TEST_ASSERT(stats.last_readback ==
                ((RTC_SUBSECINC_NOMINAL + 50U) ^ 0x01UL));
}

static void test_sync_rat_rtc_contract(void)
{
    TEST_ASSERT(RTC_SUBSECINC_NOMINAL == SYNC_RTCSUBSECINC_NOMINAL);
    TEST_ASSERT(RTC_SUBSECINC_MAX_DELTA == (uint32_t)SYNC_SUBSECINC_MAX_DELTA);
}

int main(void)
{
    test_basic_queries_and_boundaries();
    test_normal_trim_and_ordering();
    test_noop_skip();
    test_range_rejection();
    test_aux_power_recovery_and_timeout();
    test_stale_handshake_recovery();
    test_fault_injection();
    test_sync_rat_rtc_contract();

    printf("rtc_subsecinc_test: ALL 8 TEST GROUPS PASSED\n");
    return 0;
}
