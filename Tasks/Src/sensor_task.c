#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <ti/devices/DeviceFamily.h>
#include DeviceFamily_constructPath(driverlib/sys_ctrl.h)
#include <ti/drivers/Watchdog.h>
#include <ti/sysbios/knl/Clock.h>
#include <ti/sysbios/knl/Task.h>

#include "Board.h"
#include "ntc.h"
#include "nv_store.h"
#include "proto_v3.h"
#include "rf_link.h"
#include "sensor_fsm.h"
#include "sensor_task.h"
#include "time_wrap.h"

#if (CTM_ENABLE_UART_LOG != 0)
#include <stdio.h>
#include <ti/drivers/UART.h>
#endif

#if (CTM_POWER_SENSE_USE_VIN_DIVIDER != 0)
#include <ti/drivers/ADC.h>
#ifndef Board_ADC_VIN
#error "CTM_POWER_SENSE_USE_VIN_DIVIDER=1 requires Board_ADC_VIN in Board.h"
#endif
#if (CTM_VIN_DIVIDER_DEN == 0U)
#error "CTM_VIN_DIVIDER_DEN must be non-zero"
#endif
#endif

/* 睡眠对齐与射频嗅探防护常量（4 MHz RAT，1 tick = 0.25 us）。 */
#define SENSOR_SLEEP_COARSE_GUARD_TICKS  24000                                 /* 粗休眠阈值（6.0 ms） */
#define SENSOR_SLEEP_COARSE_MARGIN_TICKS 16000U                                /* 粗休眠提前量（4.0 ms） */
#define SENSOR_SLEEP_FINE_GUARD_TICKS    4000                                  /* 细休眠阈值（1.0 ms） */
#define SENSOR_SLEEP_FINE_MARGIN_TICKS   2000U                                 /* 细休眠提前量（0.5 ms） */
#define SENSOR_SLEEP_MAX_MS              35000U                                /* 单次粗休眠上限（35 s） */
#define SENSOR_FINAL_ALIGN_MAX_SPINS     20000U                                /* 末段精对齐自旋上限 */
#define SENSOR_SNIFF_MAX_PACKETS         4U                                    /* 单窗口内最多过滤帧数 */
#define SENSOR_RESTORE_GUARD_TICKS       56000U                                /* 恢复同超帧余量（14.0 ms） */
#define SENSOR_PRE_SAMPLE_LEAD_TICKS     28000U                                /* 稳态发射前预采样提前量（7.0 ms） */
#define SENSOR_INIT_RETRY_SLEEP_MS       10000U                                /* 外设初始化失败退避（10 s） */
#define SENSOR_UART_BUF_SIZE             160U                                  /* 调试日志静态行缓冲字节数 */

/* 全部大对象与驱动句柄均静态分配，确保生产任务零堆占用。 */
static sensor_fsm_t s_fsm;
static uint8_t s_tx_buf[RF_LINK_MAX_PAYLOAD];
static uint8_t s_rx_buf[RF_LINK_MAX_PAYLOAD];
static Watchdog_Handle s_wdt_handle;
typedef struct
{
    uint32_t target_wake_tick;                                                 /* 匹配 next_wake_tick 的发射戳 */
    int16_t temp_centi_c;                                                      /* 预采样温度（0.01 C） */
    bool valid;                                                                /* 缓存有效标志 */
} sensor_pre_sample_t;

static sensor_pre_sample_t s_pre_sample;
static bool s_nvs_ready;
static bool s_nvs_dirty;
static nv_store_binding_t s_pending_nv_bind;

#if (CTM_POWER_SENSE_USE_VIN_DIVIDER != 0)
static ADC_Handle s_vin_adc;
#endif

#if (CTM_ENABLE_UART_LOG != 0)
static UART_Handle s_uart_handle;
static char s_uart_buf[SENSOR_UART_BUF_SIZE];
#endif

/* 看门狗超时 NMI 回调：立即触发硬件复位，避免卡死耗尽储能电容。 */
static void sensor_wdt_callback(uintptr_t handle)
{
    (void)handle;
    SysCtrlSystemReset();
    for (;;)
    {
    }
}

static void sensor_wdt_open(void)
{
    Watchdog_Params params;
    uint32_t reload_ticks;

    Watchdog_init();
    Watchdog_Params_init(&params);
    params.resetMode = Watchdog_RESET_ON;
    params.debugStallMode = Watchdog_DEBUG_STALL_ON;
    params.callbackFxn = sensor_wdt_callback;

    s_wdt_handle = Watchdog_open(Board_WATCHDOG0, &params);
    if (s_wdt_handle != NULL)
    {
        reload_ticks = Watchdog_convertMsToTicks(s_wdt_handle,
                                                 CTM_SENSOR_WDT_TIMEOUT_MS);
        if (reload_ticks > 0U)
        {
            (void)Watchdog_setReload(s_wdt_handle, reload_ticks);
        }
    }
}

static void sensor_wdt_feed(void)
{
    if (s_wdt_handle != NULL)
    {
        Watchdog_clear(s_wdt_handle);
    }
}

#if (CTM_ENABLE_UART_LOG != 0)
static void sensor_log_open(void)
{
    UART_Params params;

    UART_init();
    UART_Params_init(&params);
    params.writeDataMode = UART_DATA_BINARY;
    params.baudRate = 115200;
    s_uart_handle = UART_open(Board_UART0, &params);
}

static void sensor_log_flush(int length)
{
    if ((s_uart_handle != NULL) && (length > 0) &&
        ((size_t)length < sizeof(s_uart_buf)))
    {
        (void)UART_write(s_uart_handle, s_uart_buf, (size_t)length);
    }
}
#else
static void sensor_log_open(void)
{
}
#endif

static bool sensor_power_sense_init(void)
{
#if (CTM_POWER_SENSE_USE_VIN_DIVIDER != 0)
    ADC_Params params;

    ADC_init();
    ADC_Params_init(&params);
    s_vin_adc = ADC_open(Board_ADC_VIN, &params);
    return (s_vin_adc != NULL);
#else
    return true;
#endif
}

/* 读取当前供电电压（uV）；选项 A 仅测 VDDS 以保持 DIO6 零分压漏电。 */
static bool sensor_read_power_uv(uint32_t *out_uv)
{
    if (out_uv == NULL)
    {
        return false;
    }

#if (CTM_POWER_SENSE_USE_VIN_DIVIDER != 0)
    {
        uint16_t raw = 0U;
        uint32_t pin_uv;
        uint64_t scaled;

        if ((s_vin_adc == NULL) ||
            (ADC_convert(s_vin_adc, &raw) != ADC_STATUS_SUCCESS))
        {
            return false;
        }
        pin_uv = ADC_convertRawToMicroVolts(s_vin_adc, raw);
        scaled = ((uint64_t)pin_uv * (uint64_t)CTM_VIN_DIVIDER_NUM) /
                 (uint64_t)CTM_VIN_DIVIDER_DEN;
        *out_uv = (scaled > (uint64_t)UINT32_MAX) ?
                  UINT32_MAX : (uint32_t)scaled;
        return true;
    }
#else
    return (ntc_read_supply_uv(out_uv) == NTC_OK);
#endif
}

/* 读取供电电压，失败时安全返回 0 uV 使状态机休眠而非盲目发射。 */
static uint32_t sensor_read_power_uv_or_zero(void)
{
    uint32_t uv = 0U;

    if (!sensor_read_power_uv(&uv))
    {
        return 0U;
    }
    return uv;
}

static void sensor_sleep_ms(uint32_t sleep_ms)
{
    uint32_t tick_us = Clock_tickPeriod;
    uint32_t rtos_ticks;

    if (tick_us == 0U)
    {
        tick_us = 10U;
    }
    if (sleep_ms > SENSOR_SLEEP_MAX_MS)
    {
        sleep_ms = SENSOR_SLEEP_MAX_MS;
    }
    rtos_ticks = (sleep_ms * 1000U) / tick_us;
    if (rtos_ticks == 0U)
    {
        rtos_ticks = 1U;
    }

    sensor_wdt_feed();
    Task_sleep(rtos_ticks);
    sensor_wdt_feed();
}

/*
 * 两级 Standby 精确定时等待：
 * 1) 始终先释放射频请求，允许单次长睡覆盖完整 30 s 周期；
 * 2) 距目标 >6 ms 走粗休眠，1~6 ms 走细休眠，末段 <=0.5 ms 有界自旋对齐。
 */
static void sensor_wait_until_rat(uint32_t target_rat)
{
    uint32_t tick_us = Clock_tickPeriod;
    uint32_t sleep_ms;
    uint32_t fine_us;
    uint32_t rtos_ticks;
    uint32_t now;
    uint32_t spin;
    int32_t rem;

    rf_link_yield();
    if (tick_us == 0U)
    {
        tick_us = 10U;
    }

    for (;;)
    {
        now = rf_link_get_rat_time();
        rem = TIME_DIFF(target_rat, now);
        if (rem <= SENSOR_SLEEP_COARSE_GUARD_TICKS)
        {
            break;
        }
        sleep_ms = ((uint32_t)rem - SENSOR_SLEEP_COARSE_MARGIN_TICKS) /
                   SENSOR_RAT_TICKS_PER_MS;
        if (sleep_ms > SENSOR_SLEEP_MAX_MS)
        {
            sleep_ms = SENSOR_SLEEP_MAX_MS;
        }
        rtos_ticks = (sleep_ms * 1000U) / tick_us;
        if (rtos_ticks == 0U)
        {
            rtos_ticks = 1U;
        }
        sensor_wdt_feed();
        Task_sleep(rtos_ticks);
        sensor_wdt_feed();
    }

    rem = TIME_DIFF(target_rat, rf_link_get_rat_time());
    if (rem > SENSOR_SLEEP_FINE_GUARD_TICKS)
    {
        fine_us = ((uint32_t)rem - SENSOR_SLEEP_FINE_MARGIN_TICKS) / 4U;
        rtos_ticks = fine_us / tick_us;
        if (rtos_ticks > 0U)
        {
            sensor_wdt_feed();
            Task_sleep(rtos_ticks);
            sensor_wdt_feed();
        }
    }

    for (spin = 0U; spin < SENSOR_FINAL_ALIGN_MAX_SPINS; spin++)
    {
        now = rf_link_get_rat_time();
        rem = TIME_DIFF(target_rat, now);
        if ((rem <= 0) || (rem > SENSOR_SLEEP_COARSE_GUARD_TICKS))
        {
            break;
        }
    }
}

/* 仅当电压达到 NVS 写入安全门限时执行掉电安全持久化。 */
static void sensor_try_flush_nvs(uint32_t supply_uv)
{
    nv_store_status_t st;

    if ((!s_nvs_ready) || (!s_nvs_dirty) ||
        (supply_uv < CTM_SENSOR_NVS_WRITE_MIN_UV))
    {
        return;
    }

    sensor_wdt_feed();
    st = nv_store_save(&s_pending_nv_bind);
    sensor_wdt_feed();

    if (st == NV_STORE_OK)
    {
        s_nvs_dirty = false;
    }

#if (CTM_ENABLE_UART_LOG != 0)
    sensor_log_flush(snprintf(s_uart_buf,
                              sizeof(s_uart_buf),
                              "[SEN] NVS_SAVE st=%d area=%u slot=%u uv=%lu\r\n",
                              (int)st,
                              (unsigned int)s_pending_nv_bind.area_id,
                              (unsigned int)s_pending_nv_bind.slot_id,
                              (unsigned long)supply_uv));
#endif
}

/*
 * 上电单信道快速 L0 锁相恢复：
 * 读取持久化绑定并在其 local_ch 分段嗅探 AREA_BCN；若槽位仍有效则直接
 * 恢复至 STEADY_L1，否则立即回退至冷启动全信道扫描入网。
 */
static bool sensor_try_fast_nvs_restore(const sensor_fsm_config_t *cfg)
{
    nv_store_binding_t nv_bind;
    sensor_binding_t fsm_bind;
    proto_area_bcn_t bcn;
    uint8_t seg_count;
    uint8_t seg;
    uint8_t pkt;
    uint8_t cur_sf_mod;
    uint8_t delta_sf;
    uint16_t win_ms;
    uint32_t supply_uv;
    uint32_t seg_start;
    uint32_t deadline;
    uint32_t rem_ms;
    uint32_t rx_sfd_tick = 0U;
    uint32_t bcn_sf_start;
    uint32_t same_sf_tx;
    uint32_t target_l1_tx;
    uint32_t next_seg;
    int32_t rem_ticks;
    int8_t rssi_dbm = 0;
    int rx_len;

    if (!s_nvs_ready)
    {
        return false;
    }

    if (nv_store_load(&nv_bind) != NV_STORE_OK)
    {
        return false;
    }

    if ((nv_bind.sensor_id != cfg->sensor_id) ||
        (nv_bind.slot_id >= PROTO_MAX_SENSORS_PER_AREA) ||
        (nv_bind.local_ch != proto_local_channel(nv_bind.area_id)) ||
        (nv_bind.sf_nom != proto_local_sf_nom(nv_bind.area_id,
                                              nv_bind.slot_id)))
    {
        return false;
    }

    seg_count = (uint8_t)(1000U / cfg->sniff_window_ms);
    win_ms = (uint16_t)(cfg->sniff_window_ms + SENSOR_SNIFF_OVERLAP_MS);

    for (seg = 0U; seg < seg_count; seg++)
    {
        supply_uv = sensor_read_power_uv_or_zero();
        while (supply_uv < cfg->vin_min_uv)
        {
            sensor_wait_until_rat(rf_link_get_rat_time() +
                                  SENSOR_RECHARGE_SLEEP_TICKS);
            supply_uv = sensor_read_power_uv_or_zero();
        }

        seg_start = rf_link_get_rat_time();
        deadline = seg_start + ((uint32_t)win_ms * SENSOR_RAT_TICKS_PER_MS);
        sensor_wdt_feed();

        if (!rf_link_set_channel(nv_bind.local_ch))
        {
            rf_link_yield();
            return false;
        }

        for (pkt = 0U; pkt < SENSOR_SNIFF_MAX_PACKETS; pkt++)
        {
            rem_ticks = TIME_DIFF(deadline, rf_link_get_rat_time());
            if (rem_ticks <= (int32_t)SENSOR_RAT_TICKS_PER_MS)
            {
                break;
            }
            rem_ms = (uint32_t)rem_ticks / SENSOR_RAT_TICKS_PER_MS;
            rx_len = rf_link_rx_sniff(s_rx_buf,
                                      (uint8_t)sizeof(s_rx_buf),
                                      rem_ms,
                                      CTM_SENSOR_SNIFF_RSSI_THR_DBM,
                                      &rssi_dbm,
                                      &rx_sfd_tick);
            sensor_wdt_feed();
            if (rx_len <= 0)
            {
                break;
            }

            if ((rx_len == (int)PROTO_AREA_BCN_LEN) &&
                proto_decode_area_bcn(s_rx_buf, (size_t)rx_len, &bcn) &&
                (bcn.area_id == nv_bind.area_id))
            {
                rf_link_yield();
                if ((bcn.occupied_mask &
                     (uint16_t)(1U << nv_bind.slot_id)) == 0U)
                {
#if (CTM_ENABLE_UART_LOG != 0)
                    sensor_log_flush(snprintf(
                        s_uart_buf,
                        sizeof(s_uart_buf),
                        "[SEN] NVS_EVICT area=%u slot=%u mask=0x%04X\r\n",
                        (unsigned int)nv_bind.area_id,
                        (unsigned int)nv_bind.slot_id,
                        (unsigned int)bcn.occupied_mask));
#endif
                    sensor_wait_until_rat(rf_link_get_rat_time() +
                                          SENSOR_RECHARGE_SLEEP_TICKS);
                    return false;
                }

                bcn_sf_start = rx_sfd_tick - SENSOR_L0_BCN_SFD_OFFSET_TICKS;
                cur_sf_mod = (uint8_t)(bcn.sf_idx_epoch %
                                       PROTO_SUPERFRAMES_PER_CYCLE);
                if (nv_bind.sf_nom == cur_sf_mod)
                {
                    same_sf_tx = bcn_sf_start + SENSOR_L1_TX_OFFSET_TICKS;
                    if (TIME_BEFORE(rf_link_get_rat_time() +
                                    SENSOR_RESTORE_GUARD_TICKS,
                                    same_sf_tx))
                    {
                        delta_sf = 0U;
                    }
                    else
                    {
                        delta_sf = PROTO_SUPERFRAMES_PER_CYCLE;
                    }
                }
                else if (nv_bind.sf_nom > cur_sf_mod)
                {
                    delta_sf = (uint8_t)(nv_bind.sf_nom - cur_sf_mod);
                }
                else
                {
                    delta_sf = (uint8_t)(PROTO_SUPERFRAMES_PER_CYCLE +
                                         nv_bind.sf_nom - cur_sf_mod);
                }

                target_l1_tx = bcn_sf_start +
                               ((uint32_t)delta_sf * SENSOR_SUPERFRAME_TICKS) +
                               SENSOR_L1_TX_OFFSET_TICKS;
                fsm_bind.area_id = nv_bind.area_id;
                fsm_bind.slot_id = nv_bind.slot_id;
                fsm_bind.sf_nom = nv_bind.sf_nom;
                fsm_bind.local_ch = nv_bind.local_ch;
                fsm_bind.valid = true;

                if (sensor_fsm_restore_binding(&s_fsm,
                                               &fsm_bind,
                                               target_l1_tx))
                {
#if (CTM_ENABLE_UART_LOG != 0)
                    sensor_log_flush(snprintf(
                        s_uart_buf,
                        sizeof(s_uart_buf),
                        "[SEN] NVS_RESTORE area=%u slot=%u ch=%u sf=%u "
                        "rssi=%d\r\n",
                        (unsigned int)nv_bind.area_id,
                        (unsigned int)nv_bind.slot_id,
                        (unsigned int)nv_bind.local_ch,
                        (unsigned int)nv_bind.sf_nom,
                        (int)rssi_dbm));
#endif
                    return true;
                }
                sensor_wait_until_rat(rf_link_get_rat_time() +
                                      SENSOR_RECHARGE_SLEEP_TICKS);
                return false;
            }
        }

        rf_link_yield();
        next_seg = seg_start +
                   ((uint32_t)cfg->sniff_window_ms *
                    SENSOR_RAT_TICKS_PER_MS) +
                   SENSOR_RECHARGE_SLEEP_TICKS;
        sensor_wait_until_rat(next_seg);
    }

    return false;
}

static void sensor_handle_sniff_bcn(const sensor_fsm_action_t *action)
{
    proto_area_bcn_t bcn;
    uint32_t start_rat;
    uint32_t deadline;
    uint32_t rem_ms;
    uint32_t rx_sfd_tick = 0U;
    int32_t rem_ticks;
    int8_t rssi_dbm = 0;
    uint8_t pkt;
    int rx_len;
    bool hit = false;

    start_rat = rf_link_get_rat_time();
    deadline = start_rat +
               ((uint32_t)action->rx_window_ms * SENSOR_RAT_TICKS_PER_MS);
    sensor_wdt_feed();

    if (rf_link_set_channel(action->channel))
    {
        for (pkt = 0U; pkt < SENSOR_SNIFF_MAX_PACKETS; pkt++)
        {
            rem_ticks = TIME_DIFF(deadline, rf_link_get_rat_time());
            if (rem_ticks <= (int32_t)SENSOR_RAT_TICKS_PER_MS)
            {
                break;
            }
            rem_ms = (uint32_t)rem_ticks / SENSOR_RAT_TICKS_PER_MS;
            rx_len = rf_link_rx_sniff(s_rx_buf,
                                      (uint8_t)sizeof(s_rx_buf),
                                      rem_ms,
                                      CTM_SENSOR_SNIFF_RSSI_THR_DBM,
                                      &rssi_dbm,
                                      &rx_sfd_tick);
            sensor_wdt_feed();
            if (rx_len <= 0)
            {
                break;
            }

            if ((rx_len == (int)PROTO_AREA_BCN_LEN) &&
                proto_decode_area_bcn(s_rx_buf, (size_t)rx_len, &bcn))
            {
                if (sensor_fsm_on_bcn_rx(&s_fsm,
                                         &bcn,
                                         rssi_dbm,
                                         rx_sfd_tick))
                {
                    hit = true;
                    break;
                }
            }
        }
    }

    rf_link_yield();

#if (CTM_ENABLE_UART_LOG != 0)
    if (hit)
    {
        sensor_log_flush(snprintf(
            s_uart_buf,
            sizeof(s_uart_buf),
            "[SEN] SNIFF_HIT ch=%u area=%u sf=%u rssi=%d\r\n",
            (unsigned int)action->channel,
            (unsigned int)bcn.area_id,
            (unsigned int)bcn.sf_idx_epoch,
            (int)rssi_dbm));
    }
#else
    (void)hit;
#endif
}

static void sensor_handle_tx_join_req(const sensor_fsm_action_t *action)
{
    proto_join_rsp_t rsp;
    uint32_t rx_sfd_tick = 0U;
    uint32_t nvs_uv;
    int8_t rssi_dbm = 0;
    int rx_len = -1;
    bool got_rsp = false;
    bool accepted = false;

    if (rf_link_set_channel(action->channel))
    {
        rx_len = rf_link_tx_then_rx(action->tx_buf,
                                    action->tx_len,
                                    s_rx_buf,
                                    (uint8_t)sizeof(s_rx_buf),
                                    action->rx_window_ms,
                                    &rssi_dbm,
                                    &rx_sfd_tick);
    }

    rf_link_yield();

    if ((rx_len == (int)PROTO_JOIN_RSP_LEN) &&
        proto_decode_join_rsp(s_rx_buf, (size_t)rx_len, &rsp))
    {
        got_rsp = true;
        accepted = sensor_fsm_on_join_rsp(&s_fsm, &rsp, rx_sfd_tick);
    }

    if (accepted)
    {
        s_pending_nv_bind.sensor_id = CTM_SENSOR_ID;
        s_pending_nv_bind.area_id = rsp.area_id;
        s_pending_nv_bind.slot_id = rsp.slot_id;
        s_pending_nv_bind.sf_nom = rsp.sf_nom;
        s_pending_nv_bind.local_ch = rsp.local_ch;
        s_pending_nv_bind.sched_ver = 0U;
        s_nvs_dirty = true;

#if (CTM_ENABLE_UART_LOG != 0)
        sensor_log_flush(snprintf(
            s_uart_buf,
            sizeof(s_uart_buf),
            "[SEN] JOIN_OK area=%u slot=%u ch=%u sf=%u rssi=%d\r\n",
            (unsigned int)rsp.area_id,
            (unsigned int)rsp.slot_id,
            (unsigned int)rsp.local_ch,
            (unsigned int)rsp.sf_nom,
            (int)rssi_dbm));
#endif
        nvs_uv = sensor_read_power_uv_or_zero();
        sensor_try_flush_nvs(nvs_uv);
    }
    else
    {
        if (sensor_fsm_get_state(&s_fsm) == SENSOR_FSM_JOINING)
        {
            sensor_fsm_on_tx_timeout(&s_fsm, rf_link_get_rat_time());
        }
#if (CTM_ENABLE_UART_LOG != 0)
        sensor_log_flush(snprintf(
            s_uart_buf,
            sizeof(s_uart_buf),
            "[SEN] JOIN_FAIL ch=%u rx=%d rsp=%u\r\n",
            (unsigned int)action->channel,
            rx_len,
            got_rsp ? 1U : 0U));
#else
        (void)got_rsp;
        (void)rssi_dbm;
#endif
    }
}

static int16_t sensor_clamp_temp_i16(int32_t temp_centi_c)
{
    if (temp_centi_c > (int32_t)INT16_MAX)
    {
        return INT16_MAX;
    }
    if (temp_centi_c <= (int32_t)CTM_SENSOR_TEMP_FAULT_SENTINEL)
    {
        return (int16_t)(CTM_SENSOR_TEMP_FAULT_SENTINEL + 1);
    }
    return (int16_t)temp_centi_c;
}

static void sensor_handle_sample_and_tx(const sensor_fsm_action_t *action,
                                        uint32_t supply_uv)
{
    proto_s_ack_t ack;
    sensor_binding_t tmp_bind;
    int32_t temp_i32 = 0;
    int16_t temp_i16 = CTM_SENSOR_TEMP_FAULT_SENTINEL;
    uint32_t rx_sfd_tick = 0U;
    uint32_t nvs_uv;
    uint16_t tx_seq = s_fsm.seq12;
    uint8_t tx_len;
    size_t built;
    int8_t rssi_dbm = 0;
    int rx_len = -1;
    bool is_l2 = (sensor_fsm_get_state(&s_fsm) == SENSOR_FSM_RETRY_L2);
    bool ack_ok = false;

    if (action->need_sample)
    {
        if (s_pre_sample.valid &&
            (s_pre_sample.target_wake_tick == s_fsm.next_wake_tick))
        {
            temp_i16 = s_pre_sample.temp_centi_c;
            s_pre_sample.valid = false;
        }
        else
        {
            s_pre_sample.valid = false;
            if (ntc_read(&temp_i32) == NTC_OK)
            {
                temp_i16 = sensor_clamp_temp_i16(temp_i32);
            }
            else
            {
                temp_i16 = CTM_SENSOR_TEMP_FAULT_SENTINEL;
            }
        }
        (void)sensor_fsm_set_measurement(&s_fsm,
                                         temp_i16,
                                         CTM_SENSOR_HUMIDITY_INVALID);
        built = sensor_fsm_build_s_data(&s_fsm, s_tx_buf, sizeof(s_tx_buf));
        if (built != PROTO_S_DATA_LEN)
        {
            sensor_fsm_on_tx_timeout(&s_fsm, rf_link_get_rat_time());
            return;
        }
        tx_len = (uint8_t)built;
    }
    else
    {
        s_pre_sample.valid = false;
        if (action->tx_len != PROTO_S_DATA_LEN)
        {
            sensor_fsm_on_tx_timeout(&s_fsm, rf_link_get_rat_time());
            return;
        }
        (void)memcpy(s_tx_buf, action->tx_buf, action->tx_len);
        tx_len = action->tx_len;
        temp_i16 = s_fsm.cached_temp_centi_c;
    }

    if (rf_link_set_channel(action->channel))
    {
        rx_len = rf_link_tx_then_rx(s_tx_buf,
                                    tx_len,
                                    s_rx_buf,
                                    (uint8_t)sizeof(s_rx_buf),
                                    action->rx_window_ms,
                                    &rssi_dbm,
                                    &rx_sfd_tick);
    }

    rf_link_yield();
    (void)rx_sfd_tick;

    if ((rx_len == (int)PROTO_S_ACK_LEN) &&
        proto_decode_s_ack(s_rx_buf, (size_t)rx_len, &ack) &&
        sensor_fsm_on_s_ack(&s_fsm, &ack, rf_link_get_rat_time()))
    {
        ack_ok = true;
        if (ack.rejoin_req)
        {
            s_nvs_dirty = false;
        }
        else if (s_nvs_dirty)
        {
            nvs_uv = sensor_read_power_uv_or_zero();
            sensor_try_flush_nvs(nvs_uv);
        }
    }
    else
    {
        sensor_fsm_on_tx_timeout(&s_fsm, rf_link_get_rat_time());
        if (!sensor_fsm_get_binding(&s_fsm, &tmp_bind))
        {
            s_nvs_dirty = false;
        }
    }

#if (CTM_ENABLE_UART_LOG != 0)
    if (ack_ok)
    {
        sensor_log_flush(snprintf(
            s_uart_buf,
            sizeof(s_uart_buf),
            "[SEN] %s_OK seq=%u t=%d mv=%lu err=%d d=%ld rssi=%d rj=%u\r\n",
            is_l2 ? "L2" : "L1",
            (unsigned int)tx_seq,
            (int)temp_i16,
            (unsigned long)(supply_uv / 1000U),
            (int)ack.phase_err_ticks,
            (long)s_fsm.drift_ticks_per_cycle,
            (int)rssi_dbm,
            ack.rejoin_req ? 1U : 0U));
    }
    else
    {
        sensor_log_flush(snprintf(
            s_uart_buf,
            sizeof(s_uart_buf),
            "[SEN] %s_TO seq=%u t=%d mv=%lu rx=%d retry=%u\r\n",
            is_l2 ? "L2" : "L1",
            (unsigned int)tx_seq,
            (int)temp_i16,
            (unsigned long)(supply_uv / 1000U),
            rx_len,
            (unsigned int)s_fsm.l2_retry_attempt));
    }
#else
    (void)ack_ok;
    (void)is_l2;
    (void)tx_seq;
    (void)supply_uv;
    (void)rssi_dbm;
#endif
}

/* 稳态发射前提前 7 ms 预采样温度，避免发射时刻 NTC 阻塞破坏时隙对齐。 */
static void sensor_sleep_until_wake(uint32_t target_wake)
{
    int32_t temp_i32 = 0;
    uint32_t pre_wake;
    uint32_t pre_uv;
    bool need_pre;

    s_pre_sample.valid = false;
    need_pre = s_fsm.binding.valid &&
               ((s_fsm.state == SENSOR_FSM_STEADY_L1) ||
                ((s_fsm.state == SENSOR_FSM_RETRY_L2) &&
                 (!s_fsm.has_cached_sample))) &&
               (target_wake == s_fsm.next_wake_tick);
    if (!need_pre)
    {
        sensor_wait_until_rat(target_wake);
        return;
    }

    pre_wake = target_wake - SENSOR_PRE_SAMPLE_LEAD_TICKS;
    sensor_wait_until_rat(pre_wake);
    sensor_wdt_feed();
    pre_uv = sensor_read_power_uv_or_zero();
    if (pre_uv >= s_fsm.cfg.steady_min_uv)
    {
        if (ntc_read(&temp_i32) == NTC_OK)
        {
            s_pre_sample.temp_centi_c = sensor_clamp_temp_i16(temp_i32);
        }
        else
        {
            s_pre_sample.temp_centi_c = CTM_SENSOR_TEMP_FAULT_SENTINEL;
        }
        s_pre_sample.target_wake_tick = target_wake;
        s_pre_sample.valid = true;
    }

    sensor_wait_until_rat(target_wake);
}

void sensor_task_run(void)
{
    sensor_fsm_config_t cfg;
    sensor_fsm_action_t action;
    uint32_t supply_uv;
    uint32_t now_rat;

    sensor_wdt_open();
    sensor_log_open();

    /* 关键外设初始化失败时保持 Standby 退避，交由看门狗/人工排查恢复。 */
    while ((!ntc_init()) || (!rf_link_init()) || (!sensor_power_sense_init()))
    {
        rf_link_yield();
#if (CTM_ENABLE_UART_LOG != 0)
        sensor_log_flush(snprintf(s_uart_buf,
                                  sizeof(s_uart_buf),
                                  "[SEN] INIT_RETRY\r\n"));
#endif
        sensor_sleep_ms(SENSOR_INIT_RETRY_SLEEP_MS);
    }

    rf_link_yield();
    s_nvs_ready = nv_store_init();
    s_nvs_dirty = false;
    s_pre_sample.valid = false;

    sensor_fsm_config_init(&cfg, CTM_SENSOR_ID);
    cfg.vin_min_uv = CTM_SENSOR_COLD_MIN_UV;
    cfg.steady_min_uv = CTM_SENSOR_STEADY_MIN_UV;
    cfg.sniff_window_ms = CTM_SENSOR_SNIFF_WINDOW_MS;
    if (!sensor_fsm_init(&s_fsm, &cfg, rf_link_get_rat_time()))
    {
        for (;;)
        {
            sensor_sleep_ms(SENSOR_INIT_RETRY_SLEEP_MS);
        }
    }

#if (CTM_ENABLE_UART_LOG != 0)
    sensor_log_flush(snprintf(
        s_uart_buf,
        sizeof(s_uart_buf),
        "[SEN] BOOT id=0x%04X nvs=%u opt=%u thr=%d\r\n",
        (unsigned int)CTM_SENSOR_ID,
        s_nvs_ready ? 1U : 0U,
        (unsigned int)CTM_POWER_SENSE_USE_VIN_DIVIDER,
        (int)CTM_SENSOR_SNIFF_RSSI_THR_DBM));
#endif

    if (!sensor_try_fast_nvs_restore(&cfg))
    {
        (void)sensor_fsm_init(&s_fsm, &cfg, rf_link_get_rat_time());
    }

    for (;;)
    {
        sensor_wdt_feed();
        supply_uv = sensor_read_power_uv_or_zero();
        now_rat = rf_link_get_rat_time();

        if (!sensor_fsm_step(&s_fsm, now_rat, supply_uv, &action))
        {
            rf_link_yield();
            sensor_sleep_ms(SENSOR_INIT_RETRY_SLEEP_MS);
            continue;
        }

        switch (action.type)
        {
            case SENSOR_ACT_SLEEP:
                sensor_sleep_until_wake(action.wake_rat_tick);
                break;

            case SENSOR_ACT_SNIFF_BCN:
                sensor_handle_sniff_bcn(&action);
                break;

            case SENSOR_ACT_TX_JOIN_REQ:
                sensor_handle_tx_join_req(&action);
                break;

            case SENSOR_ACT_SAMPLE_AND_TX_DATA:
                sensor_handle_sample_and_tx(&action, supply_uv);
                break;

            default:
                rf_link_yield();
                sensor_sleep_ms(SENSOR_INIT_RETRY_SLEEP_MS);
                break;
        }
    }
}
