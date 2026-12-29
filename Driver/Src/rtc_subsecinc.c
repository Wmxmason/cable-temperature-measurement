#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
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

/*
 * 模块静态统计上下文（零动态堆分配）。
 * 注意：rtc_subsecinc_apply() 仅允许在 RF 空闲 / T_guard_sf 保护带且使用
 * XOSC_LF 的板卡上调用，严禁与 RF 活动态或 RAT-RTC 同步并发执行。
 */
static rtc_subsecinc_stats_t s_stats;

static bool rtc_subsecinc_wait_aux_on(void)
{
    uint32_t loops;

    for (loops = 0U; loops < RTC_SUBSECINC_AUX_TIMEOUT_LOOPS; loops++)
    {
        if ((AONWUCPowerStatusGet() & AONWUC_AUX_POWER_ON) != 0U)
        {
            return true;
        }
    }

    return false;
}

static bool rtc_subsecinc_wait_ack(bool expected_high)
{
    uint32_t loops;
    uint32_t ctl;
    bool ack_high;

    for (loops = 0U; loops < RTC_SUBSECINC_ACK_TIMEOUT_LOOPS; loops++)
    {
        ctl = HWREG(AUX_WUC_BASE + AUX_WUC_O_RTCSUBSECINCCTL);
        ack_high = ((ctl & AUX_WUC_RTCSUBSECINCCTL_UPD_ACK) != 0U);
        if (ack_high == expected_high)
        {
            return true;
        }
    }

    return false;
}

bool rtc_subsecinc_is_valid(uint32_t value)
{
    return (value >= RTC_SUBSECINC_MIN) && (value <= RTC_SUBSECINC_MAX);
}

bool rtc_subsecinc_is_xosc_lf(void)
{
    return (CCFGRead_SCLK_LF_OPTION() == CCFGREAD_SCLK_LF_OPTION_XOSC_LF);
}

uint32_t rtc_subsecinc_read(void)
{
    return (AONRTCSubSecIncrGet() & RTC_SUBSECINC_MASK);
}

uint64_t rtc_subsecinc_read_aon_rtc_64(void)
{
    return AONRTCCurrent64BitValueGet();
}

rtc_subsecinc_status_t rtc_subsecinc_apply(uint32_t target_subsecinc)
{
    uintptr_t key;
    uint32_t current;
    uint32_t ctl;
    uint32_t readback;

    /* 1. 范围校验：越界直接拒绝，不进入临界区且不触碰硬件。 */
    if (!rtc_subsecinc_is_valid(target_subsecinc))
    {
        s_stats.range_reject_count++;
        return RTC_SUBSECINC_ERR_RANGE;
    }

    /* 2. 进入全局中断临界区，防止与中断上下文并发访问 AUX_WUC。 */
    key = HwiP_disable();

    /* 3. 临界区内判断目标值是否已生效，避免 TOCTOU 竞态。 */
    current = AONRTCSubSecIncrGet() & RTC_SUBSECINC_MASK;
    if (current == target_subsecinc)
    {
        s_stats.noop_count++;
        s_stats.last_readback = current;
        HwiP_restore(key);
        return RTC_SUBSECINC_OK;
    }

    /* 4. 访问 AUX_WUC 前确保 AUX 电源域已上电。 */
    if ((AONWUCPowerStatusGet() & AONWUC_AUX_POWER_ON) == 0U)
    {
        AONWUCAuxWakeupEvent(AONWUC_AUX_WAKEUP);
        SysCtrlAonSync();
        if (!rtc_subsecinc_wait_aux_on())
        {
            s_stats.aux_timeout_count++;
            HwiP_restore(key);
            return RTC_SUBSECINC_ERR_AUX_TIMEOUT;
        }
    }

    /* 5. 握手前置清理：UPD_ACK 与 UPD_REQ 一致前严禁修改 UPD_REQ。 */
    ctl = HWREG(AUX_WUC_BASE + AUX_WUC_O_RTCSUBSECINCCTL);
    if ((ctl & AUX_WUC_RTCSUBSECINCCTL_UPD_REQ) != 0U)
    {
        if (!rtc_subsecinc_wait_ack(true))
        {
            s_stats.ack_timeout_count++;
            HwiP_restore(key);
            return RTC_SUBSECINC_ERR_ACK_TIMEOUT;
        }
        HWREG(AUX_WUC_BASE + AUX_WUC_O_RTCSUBSECINCCTL) = 0U;
    }

    if (!rtc_subsecinc_wait_ack(false))
    {
        s_stats.ack_timeout_count++;
        HwiP_restore(key);
        return RTC_SUBSECINC_ERR_ACK_TIMEOUT;
    }

    /* 6. 写入 24 位目标值（必须先于 UPD_REQ 置位）。 */
    HWREG(AUX_WUC_BASE + AUX_WUC_O_RTCSUBSECINC0) =
        target_subsecinc & AUX_WUC_RTCSUBSECINC0_INC15_0_M;
    HWREG(AUX_WUC_BASE + AUX_WUC_O_RTCSUBSECINC1) =
        (target_subsecinc >> 16U) & AUX_WUC_RTCSUBSECINC1_INC23_16_M;

    /* 7. 置位 UPD_REQ 并等待 UPD_ACK 上升沿。 */
    HWREG(AUX_WUC_BASE + AUX_WUC_O_RTCSUBSECINCCTL) =
        AUX_WUC_RTCSUBSECINCCTL_UPD_REQ;
    if (!rtc_subsecinc_wait_ack(true))
    {
        s_stats.ack_timeout_count++;
        HwiP_restore(key);
        return RTC_SUBSECINC_ERR_ACK_TIMEOUT;
    }

    /* 8. 清零 UPD_REQ 并等待 UPD_ACK 下降沿，随后同步 AON 接口。 */
    HWREG(AUX_WUC_BASE + AUX_WUC_O_RTCSUBSECINCCTL) = 0U;
    if (!rtc_subsecinc_wait_ack(false))
    {
        s_stats.ack_timeout_count++;
        HwiP_restore(key);
        return RTC_SUBSECINC_ERR_ACK_TIMEOUT;
    }
    SysCtrlAonSync();

    /* 9. 回读 AON_RTC:SUBSECINC 确认新值生效后退出临界区。 */
    readback = AONRTCSubSecIncrGet() & RTC_SUBSECINC_MASK;
    s_stats.last_readback = readback;
    if (readback != target_subsecinc)
    {
        s_stats.verify_fail_count++;
        HwiP_restore(key);
        return RTC_SUBSECINC_ERR_VERIFY;
    }

    s_stats.last_applied = readback;
    s_stats.apply_count++;
    HwiP_restore(key);
    return RTC_SUBSECINC_OK;
}

rtc_subsecinc_status_t rtc_subsecinc_apply_offset(int32_t delta_lsb)
{
    uint32_t target;

    if ((delta_lsb < -(int32_t)RTC_SUBSECINC_MAX_DELTA) ||
        (delta_lsb > (int32_t)RTC_SUBSECINC_MAX_DELTA))
    {
        s_stats.range_reject_count++;
        return RTC_SUBSECINC_ERR_RANGE;
    }

    target = (uint32_t)((int32_t)RTC_SUBSECINC_NOMINAL + delta_lsb);
    return rtc_subsecinc_apply(target);
}

rtc_subsecinc_status_t rtc_subsecinc_reset_nominal(void)
{
    return rtc_subsecinc_apply(RTC_SUBSECINC_NOMINAL);
}

void rtc_subsecinc_get_stats(rtc_subsecinc_stats_t *stats)
{
    if (stats != NULL)
    {
        *stats = s_stats;
    }
}

void rtc_subsecinc_reset_stats(void)
{
    memset(&s_stats, 0, sizeof(s_stats));
}
