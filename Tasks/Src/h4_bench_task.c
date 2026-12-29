#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <ti/sysbios/knl/Clock.h>
#include <ti/sysbios/knl/Task.h>

#include "Board.h"
#include "h4_bench_task.h"
#include "proto_v3.h"
#include "rf_slot_engine.h"
#include "rtc_subsecinc.h"
#include "sync_rat_rtc.h"
#include "time_wrap.h"

#if (CTM_ENABLE_UART_LOG != 0)
#include <stdio.h>
#include <ti/drivers/UART.h>
#endif

/* H4 超帧与台架公共常量（4 MHz RAT，1 tick = 0.25 us）。 */
#define H4_AREA_ID                      0x00A1U                                /* 台架区域信标编号 */
#define H4_PEER_ID                      0x00B2U                                /* 台架对端中继编号 */
#define H4_SCHED_VER                    1U                                     /* 固定排程版本号 */
#define H4_FREE_L2_OFFSET               1U                                     /* 下一空闲 L2 超帧偏移 */
#define H4_BCN_PREAMBLE_MS              4U                                     /* L0 信标前导时长（ms） */
#define H4_BCN_SFD_OFFSET_TICKS         20160U                                 /* 4.40 ms 前导 + 0.64 ms 同步 */
#define H4_P0_TX_SFD_DELAY_TICKS        6720U                                  /* 4B 前导 + 4B 同步 + 启动余量 */
#define H4_START_DELAY_TICKS            40000U                                 /* 首次超帧启动提前量（10 ms） */
#define H4_P0_OFFSET_TICKS              360000UL                               /* P0 偏移（+90.00 ms） */
#define H4_P2_OFFSET_TICKS              600000UL                               /* P2 偏移（+150.00 ms） */
#define H4_P4_OFFSET_TICKS              840000UL                               /* P4 偏移（+210.00 ms） */
#define H4_IDLE_OFFSET_TICKS            1040000UL                              /* 空闲窗口起点（+260.00 ms） */
#define H4_WBYP_OFFSET_TICKS            3240000UL                              /* W_byp 偏移（+810.00 ms） */
#define H4_RF_LEAD_50K_TICKS            16000U                                 /* 50k 频综锁定提前量（4.0 ms） */
#define H4_RF_LEAD_LRM_TICKS            20000U                                 /* LRM 切频锁定提前量（5.0 ms） */
#define H4_P4_JAM_OFFSET_TICKS          1600U                                  /* P4 干扰载波起点（+0.40 ms） */
#define H4_P4_JAM_PREAMBLE_MS           5U                                     /* P4 干扰载波时长（5 ms） */
#define H4_P4_BUSY_SF_MOD               10U                                    /* 每 10 超帧注入一次 LBT 忙 */
#define H4_P4_BUSY_SF_REM               5U                                     /* 忙注入超帧余数 */
#define H4_SUM_INTERVAL_SF              10U                                    /* 汇总日志打印周期（超帧） */
#define H4_RTC_TEST_DELTA_LSB           839UL                                  /* ±100 ppm SUBSECINC 偏移 */
#define H4_RTC_TEST_SLEEP_MS            500U                                   /* Standby 保持验证休眠（ms） */
#define H4_INIT_RETRY_SLEEP_MS          1000U                                  /* RF 初始化失败退避（ms） */
#define H4_ACQ_WINDOW_TICKS             6000000UL                              /* 初始信标捕获窗（1.50 s） */
#define H4_MAX_MISS_STREAK              5U                                     /* 连续丢 P0 重捕阈值 */
#define H4_SLEEP_COARSE_GUARD_TICKS     24000                                  /* 粗休眠阈值（6.0 ms） */
#define H4_SLEEP_COARSE_MARGIN_TICKS    16000U                                 /* 粗休眠提前量（4.0 ms） */
#define H4_SLEEP_FINE_GUARD_TICKS       4000                                   /* 细休眠阈值（1.0 ms） */
#define H4_SLEEP_FINE_MARGIN_TICKS      2000U                                  /* 细休眠提前量（0.5 ms） */
#define H4_SLEEP_MAX_MS                 1000U                                  /* 单次休眠上限（ms） */
#define H4_FINAL_ALIGN_MAX_SPINS        20000U                                 /* 末段精对齐自旋上限 */
#define H4_MAX_CATCHUP_SF               16U                                    /* 单轮超帧追赶上限 */
#define H4_UART_BUF_SIZE                192U                                   /* UART 静态行缓冲字节数 */

/* 全部收发缓冲与状态均静态分配，零动态堆占用。 */
#if (CTM_H4_ROLE == 0)
static uint8_t s_tx_buf[RF_SLOT_MAX_PAYLOAD];
#else
static uint8_t s_rx_buf[RF_SLOT_MAX_PAYLOAD];
#endif
static uint8_t s_ack_buf[RF_SLOT_MAX_PAYLOAD];

#if (CTM_ENABLE_UART_LOG != 0)
static UART_Handle s_uart_handle;
static char s_uart_buf[H4_UART_BUF_SIZE];

static void h4_log_open(void)
{
    UART_Params params;

    UART_init();
    UART_Params_init(&params);
    params.writeDataMode = UART_DATA_BINARY;
    params.baudRate = 115200;
    s_uart_handle = UART_open(Board_UART0, &params);
}

static void h4_log_flush(int length)
{
    if ((s_uart_handle != NULL) && (length > 0) &&
        ((size_t)length < sizeof(s_uart_buf)))
    {
        (void)UART_write(s_uart_handle, s_uart_buf, (size_t)length);
    }
}

static void h4_log_error(const char *msg)
{
    if ((s_uart_handle != NULL) && (msg != NULL))
    {
        (void)UART_write(s_uart_handle, msg, strlen(msg));
    }
}

static void h4_log_rtc_test(char role,
                            bool pass,
                            bool xosc_lf,
                            uint32_t nom,
                            uint32_t pos_rb,
                            uint32_t neg_rb,
                            uint32_t rst_rb,
                            bool rej_ok)
{
    h4_log_flush(snprintf(
        s_uart_buf,
        sizeof(s_uart_buf),
        "H4_RTC_TEST role=%c pass=%u xosc_lf=%u nom=0x%08lx "
        "pos=0x%08lx neg=0x%08lx rst=0x%08lx rej=%u\r\n",
        role,
        pass ? 1U : 0U,
        xosc_lf ? 1U : 0U,
        (unsigned long)nom,
        (unsigned long)pos_rb,
        (unsigned long)neg_rb,
        (unsigned long)rst_rb,
        rej_ok ? 1U : 0U));
}
#else
static void h4_log_open(void)
{
}

static void h4_log_error(const char *msg)
{
    (void)msg;
}

static void h4_log_rtc_test(char role,
                            bool pass,
                            bool xosc_lf,
                            uint32_t nom,
                            uint32_t pos_rb,
                            uint32_t neg_rb,
                            uint32_t rst_rb,
                            bool rej_ok)
{
    (void)role;
    (void)pass;
    (void)xosc_lf;
    (void)nom;
    (void)pos_rb;
    (void)neg_rb;
    (void)rst_rb;
    (void)rej_ok;
}
#endif

static void h4_sleep_ms(uint32_t sleep_ms)
{
    uint32_t tick_us = Clock_tickPeriod;
    uint32_t rtos_ticks;

    if (tick_us == 0U)
    {
        tick_us = 10U;
    }
    if (sleep_ms > H4_SLEEP_MAX_MS)
    {
        sleep_ms = H4_SLEEP_MAX_MS;
    }
    rtos_ticks = (sleep_ms * 1000U) / tick_us;
    if (rtos_ticks == 0U)
    {
        rtos_ticks = 1U;
    }
    Task_sleep(rtos_ticks);
}

/*
 * 精确定时等待（与 H3 相同策略）：
 * 距目标 >6 ms 粗休眠，1~6 ms 细休眠，末段有界自旋对齐 4 MHz RAT。
 */
static void h4_wait_until_rat(uint32_t target_rat)
{
    uint32_t tick_us = Clock_tickPeriod;
    uint32_t sleep_ms;
    uint32_t fine_us;
    uint32_t rtos_ticks;
    uint32_t now;
    uint32_t spin;
    int32_t rem;

    if (tick_us == 0U)
    {
        tick_us = 10U;
    }

    for (;;)
    {
        now = rf_slot_get_rat_time();
        rem = TIME_DIFF(target_rat, now);
        if (rem <= H4_SLEEP_COARSE_GUARD_TICKS)
        {
            break;
        }
        sleep_ms = ((uint32_t)rem - H4_SLEEP_COARSE_MARGIN_TICKS) /
                   RF_SLOT_RAT_TICKS_PER_MS;
        if (sleep_ms > H4_SLEEP_MAX_MS)
        {
            sleep_ms = H4_SLEEP_MAX_MS;
        }
        rtos_ticks = (sleep_ms * 1000U) / tick_us;
        if (rtos_ticks == 0U)
        {
            rtos_ticks = 1U;
        }
        Task_sleep(rtos_ticks);
    }

    rem = TIME_DIFF(target_rat, rf_slot_get_rat_time());
    if (rem > H4_SLEEP_FINE_GUARD_TICKS)
    {
        fine_us = ((uint32_t)rem - H4_SLEEP_FINE_MARGIN_TICKS) / 4U;
        rtos_ticks = fine_us / tick_us;
        if (rtos_ticks > 0U)
        {
            Task_sleep(rtos_ticks);
        }
    }

    for (spin = 0U; spin < H4_FINAL_ALIGN_MAX_SPINS; spin++)
    {
        now = rf_slot_get_rat_time();
        rem = TIME_DIFF(target_rat, now);
        if ((rem <= 0) || (rem > H4_SLEEP_COARSE_GUARD_TICKS))
        {
            break;
        }
    }
}

/*
 * 启动阶段 0：在 RF 休眠态下验证 RTCSUBSECINC 写入、Standby 保持与越界拒绝。
 */
static void h4_run_rtc_selftest(char role)
{
    bool xosc_lf;
    uint32_t nom;
    uint32_t pos_target = RTC_SUBSECINC_NOMINAL + H4_RTC_TEST_DELTA_LSB;
    uint32_t neg_target = RTC_SUBSECINC_NOMINAL - H4_RTC_TEST_DELTA_LSB;
    rtc_subsecinc_status_t st_pos;
    rtc_subsecinc_status_t st_neg;
    rtc_subsecinc_status_t st_rej;
    rtc_subsecinc_status_t st_rst;
    uint32_t pos_rb;
    uint32_t neg_rb;
    uint32_t rej_rb;
    uint32_t rst_rb;
    bool rej_ok;
    bool pass;

    xosc_lf = rtc_subsecinc_is_xosc_lf();
    nom = rtc_subsecinc_read();

    st_pos = rtc_subsecinc_apply(pos_target);
    h4_sleep_ms(H4_RTC_TEST_SLEEP_MS);
    pos_rb = rtc_subsecinc_read();

    st_neg = rtc_subsecinc_apply(neg_target);
    h4_sleep_ms(H4_RTC_TEST_SLEEP_MS);
    neg_rb = rtc_subsecinc_read();

    st_rej = rtc_subsecinc_apply(RTC_SUBSECINC_MAX + 1UL);
    rej_rb = rtc_subsecinc_read();
    rej_ok = (st_rej == RTC_SUBSECINC_ERR_RANGE) && (rej_rb == neg_rb);

    st_rst = rtc_subsecinc_reset_nominal();
    rst_rb = rtc_subsecinc_read();

    pass = xosc_lf &&
           (st_pos == RTC_SUBSECINC_OK) && (pos_rb == pos_target) &&
           (st_neg == RTC_SUBSECINC_OK) && (neg_rb == neg_target) &&
           rej_ok &&
           (st_rst == RTC_SUBSECINC_OK) && (rst_rb == RTC_SUBSECINC_NOMINAL);

    h4_log_rtc_test(role,
                    pass,
                    xosc_lf,
                    nom,
                    pos_rb,
                    neg_rb,
                    rst_rb,
                    rej_ok);
}

#if (CTM_H4_ROLE == 0)
static size_t h4_encode_test_agg(uint32_t sf_idx,
                                 uint8_t batch_seq,
                                 bool is_lrm,
                                 uint8_t *out_buf,
                                 size_t out_max)
{
    proto_agg_data_t agg;
    uint8_t count;
    uint8_t i;

    memset(&agg, 0, sizeof(agg));
    count = is_lrm ? PROTO_AGG_MAX_RECORDS_LRM : PROTO_AGG_MAX_RECORDS_50K;
    agg.is_bypass = is_lrm;
    agg.is_lrm = is_lrm;
    agg.rate_200k = false;
    agg.sched_ver = H4_SCHED_VER;
    agg.hop_dst = H4_PEER_ID;
    agg.hop_src = H4_AREA_ID;
    agg.batch_seq = batch_seq;
    agg.record_count = count;

    for (i = 0U; i < count; i++)
    {
        agg.records[i].area_id = H4_AREA_ID;
        agg.records[i].sensor_id = (uint16_t)(0x0010U + i);
        agg.records[i].temp_centi_c = (int16_t)(2500 +
                                               (int16_t)((sf_idx + i) & 0xFFU));
        agg.records[i].hum_centi_pct = (uint16_t)(4500U +
                                                  (uint16_t)(i * 25U));
        agg.records[i].seq12 = (uint16_t)((sf_idx + i) & PROTO_SEQ12_MASK);
        agg.records[i].age4 = (uint8_t)(i & PROTO_AGE4_MASK);
    }

    return proto_encode_agg_data(&agg, out_buf, out_max);
}

static bool h4_verify_chain_ack(const rf_slot_tx_result_t *res,
                                uint8_t expected_seq,
                                bool expect_bypass)
{
    proto_chain_ack_t ack;

    if ((res == NULL) || (res->status != RF_SLOT_TX_ACK_OK))
    {
        return false;
    }
    if (!proto_decode_chain_ack(s_ack_buf, res->ack_len, &ack))
    {
        return false;
    }
    if ((ack.echo_batch_seq != expected_seq) ||
        (ack.is_bypass_ack != expect_bypass))
    {
        return false;
    }
    return true;
}

typedef struct
{
    uint32_t sf_idx;                                                           /* 记录所属超帧号 */
    bool pending;                                                              /* 是否有待打印 W_byp 日志 */
    bool ok;                                                                   /* W_byp 往返是否成功 */
    uint32_t rtt_us;                                                           /* W_byp 往返耗时（us） */
    uint32_t sw_lrm_us;                                                        /* 50k->LRM 切换耗时（us） */
    uint32_t sw_50k_us;                                                        /* LRM->50k 切换耗时（us） */
    int8_t rssi_dbm;                                                           /* 收到的 ACK RSSI（dBm） */
} h4_a_wbyp_log_t;

static void h4_a_log_sf(uint32_t sf_idx,
                        bool p0_ok,
                        int32_t p0_m_us,
                        int8_t p0_rssi,
                        bool p2_ok,
                        int32_t p2_m_us,
                        uint16_t p2_cs)
{
#if (CTM_ENABLE_UART_LOG != 0)
    h4_log_flush(snprintf(
        s_uart_buf,
        sizeof(s_uart_buf),
        "H4_A sf=%lu p0_ok=%u p0_m_us=%ld p0_rssi=%d "
        "p2_ok=%u p2_m_us=%ld p2_cs=0x%04x\r\n",
        (unsigned long)sf_idx,
        p0_ok ? 1U : 0U,
        (long)p0_m_us,
        (int)p0_rssi,
        p2_ok ? 1U : 0U,
        (long)p2_m_us,
        (unsigned int)p2_cs));
#else
    (void)sf_idx;
    (void)p0_ok;
    (void)p0_m_us;
    (void)p0_rssi;
    (void)p2_ok;
    (void)p2_m_us;
    (void)p2_cs;
#endif
}

static void h4_a_log_busy(uint32_t sf_idx,
                          bool busy_ok,
                          uint16_t st,
                          uint16_t cs,
                          uint16_t tx)
{
#if (CTM_ENABLE_UART_LOG != 0)
    h4_log_flush(snprintf(
        s_uart_buf,
        sizeof(s_uart_buf),
        "H4_A_LBT_BUSY sf=%lu busy_ok=%u st=%u cs=0x%04x tx=0x%04x\r\n",
        (unsigned long)sf_idx,
        busy_ok ? 1U : 0U,
        (unsigned int)st,
        (unsigned int)cs,
        (unsigned int)tx));
#else
    (void)sf_idx;
    (void)busy_ok;
    (void)st;
    (void)cs;
    (void)tx;
#endif
}

static void h4_a_log_wbyp(const h4_a_wbyp_log_t *log)
{
#if (CTM_ENABLE_UART_LOG != 0)
    h4_log_flush(snprintf(
        s_uart_buf,
        sizeof(s_uart_buf),
        "H4_A_WBYP sf=%lu ok=%u rtt_us=%lu sw_lrm_us=%lu "
        "sw_50k_us=%lu rssi=%d\r\n",
        (unsigned long)log->sf_idx,
        log->ok ? 1U : 0U,
        (unsigned long)log->rtt_us,
        (unsigned long)log->sw_lrm_us,
        (unsigned long)log->sw_50k_us,
        (int)log->rssi_dbm));
#else
    (void)log;
#endif
}

static void h4_a_log_sum(uint32_t sf_idx,
                         uint32_t p0_ok,
                         uint32_t p0_tot,
                         uint32_t p2_ok,
                         uint32_t p2_tot,
                         uint32_t busy_ok,
                         uint32_t busy_tot,
                         uint32_t wbyp_ok,
                         uint32_t wbyp_tot,
                         int32_t min_m_us,
                         uint32_t max_wbyp_us,
                         uint32_t max_sw_us,
                         uint32_t rf_err)
{
#if (CTM_ENABLE_UART_LOG != 0)
    h4_log_flush(snprintf(
        s_uart_buf,
        sizeof(s_uart_buf),
        "H4_A_SUM sf=%lu p0=%lu/%lu p2=%lu/%lu busy=%lu/%lu "
        "wbyp=%lu/%lu min_m_us=%ld max_wbyp_us=%lu max_sw_us=%lu "
        "err=%lu\r\n",
        (unsigned long)sf_idx,
        (unsigned long)p0_ok,
        (unsigned long)p0_tot,
        (unsigned long)p2_ok,
        (unsigned long)p2_tot,
        (unsigned long)busy_ok,
        (unsigned long)busy_tot,
        (unsigned long)wbyp_ok,
        (unsigned long)wbyp_tot,
        (long)min_m_us,
        (unsigned long)max_wbyp_us,
        (unsigned long)max_sw_us,
        (unsigned long)rf_err));
#else
    (void)sf_idx;
    (void)p0_ok;
    (void)p0_tot;
    (void)p2_ok;
    (void)p2_tot;
    (void)busy_ok;
    (void)busy_tot;
    (void)wbyp_ok;
    (void)wbyp_tot;
    (void)min_m_us;
    (void)max_wbyp_us;
    (void)max_sw_us;
    (void)rf_err;
#endif
}

static void h4_run_board_a(void)
{
    uint32_t sf_anchor;
    uint32_t sf_idx = 0U;
    uint32_t p0_ok_cnt = 0U;
    uint32_t p0_tot_cnt = 0U;
    uint32_t p2_ok_cnt = 0U;
    uint32_t p2_tot_cnt = 0U;
    uint32_t busy_ok_cnt = 0U;
    uint32_t busy_tot_cnt = 0U;
    uint32_t wbyp_ok_cnt = 0U;
    uint32_t wbyp_tot_cnt = 0U;
    int32_t min_m_us = 0;
    bool has_margin = false;
    uint32_t max_wbyp_us = 0U;
    uint32_t max_sw_us = 0U;
    h4_a_wbyp_log_t wbyp_log;

    memset(&wbyp_log, 0, sizeof(wbyp_log));
    sf_anchor = rf_slot_get_rat_time() + H4_START_DELAY_TICKS;

    for (;;)
    {
        proto_area_bcn_t bcn;
        rf_slot_tx_result_t p0_res;
        rf_slot_tx_result_t p2_res;
        rf_slot_tx_result_t p4_res;
        rf_slot_tx_result_t wbyp_res;
        rf_slot_stats_t stats_before;
        rf_slot_stats_t stats_after;
        uint32_t p0_start = sf_anchor + H4_P0_OFFSET_TICKS;
        uint32_t p2_start = sf_anchor + H4_P2_OFFSET_TICKS;
        uint32_t p4_start = sf_anchor + H4_P4_OFFSET_TICKS;
        uint32_t wbyp_start = sf_anchor + H4_WBYP_OFFSET_TICKS;
        uint32_t next_anchor = sf_anchor + RF_SLOT_SUPERFRAME_TICKS;
        uint8_t p0_ch = (uint8_t)(sf_idx & 3U);
        uint8_t p2_ch = (uint8_t)((sf_idx + 1U) & 3U);
        uint8_t p4_ch = (uint8_t)((sf_idx + 2U) & 3U);
        uint8_t wbyp_ch = (uint8_t)(sf_idx & 3U);
        uint8_t p0_seq = (uint8_t)(sf_idx & 0xFFU);
        uint8_t p2_seq = (uint8_t)((sf_idx + 0x40U) & 0xFFU);
        uint8_t wbyp_seq = (uint8_t)((sf_idx + 0x80U) & 0xFFU);
        bool do_p4 = ((sf_idx % H4_P4_BUSY_SF_MOD) == H4_P4_BUSY_SF_REM);
        bool do_wbyp = proto_is_wbyp_superframe(sf_idx);
        bool p0_ok = false;
        bool p2_ok = false;
        bool busy_ok = false;
        int32_t p0_m_us = 0;
        int32_t p2_m_us = 0;
        size_t tx_len;
        uint32_t catchup;
        uint32_t now;

        /* L0：+0.00 ms，ch0 发送 4 ms 长前导 AREA_BCN。 */
        memset(&bcn, 0, sizeof(bcn));
        bcn.join_permit = true;
        bcn.area_id = H4_AREA_ID;
        bcn.sf_idx_epoch = (uint16_t)(sf_idx & 0xFFFFU);
        bcn.occupied_mask = 0U;
        bcn.sched_ver = H4_SCHED_VER;
        bcn.free_l2_offset = H4_FREE_L2_OFFSET;
        bcn.rtc_stamp = (uint16_t)((sf_anchor >> 12) & 0xFFFFU);
        tx_len = proto_encode_area_bcn(&bcn, s_tx_buf, sizeof(s_tx_buf));
        if (tx_len > 0U)
        {
            (void)rf_slot_local_send_bcn(0U,
                                         sf_anchor,
                                         true,
                                         s_tx_buf,
                                         (uint8_t)tx_len,
                                         H4_BCN_PREAMBLE_MS);
        }

        /* P0：+90.00 ms，无 LBT 发送 91 B AGG_DATA 并校验 CHAIN_ACK。 */
        tx_len = h4_encode_test_agg(sf_idx,
                                    p0_seq,
                                    false,
                                    s_tx_buf,
                                    sizeof(s_tx_buf));
        h4_wait_until_rat(p0_start - H4_RF_LEAD_50K_TICKS);
        (void)rf_slot_pipe_tx_ack(p0_ch,
                                  p0_start,
                                  false,
                                  s_tx_buf,
                                  (uint8_t)tx_len,
                                  s_ack_buf,
                                  (uint8_t)sizeof(s_ack_buf),
                                  &p0_res);
        p0_tot_cnt++;
        p0_m_us = p0_res.tail_margin_ticks / 4;
        if (h4_verify_chain_ack(&p0_res, p0_seq, false))
        {
            p0_ok = true;
            p0_ok_cnt++;
            if ((!has_margin) || (p0_m_us < min_m_us))
            {
                min_m_us = p0_m_us;
                has_margin = true;
            }
        }

        /* P2：+150.00 ms，启用 S1 2.00 ms LBT 发送 91 B AGG_DATA。 */
        tx_len = h4_encode_test_agg(sf_idx,
                                    p2_seq,
                                    false,
                                    s_tx_buf,
                                    sizeof(s_tx_buf));
        h4_wait_until_rat(p2_start - H4_RF_LEAD_50K_TICKS);
        (void)rf_slot_pipe_tx_ack(p2_ch,
                                  p2_start,
                                  true,
                                  s_tx_buf,
                                  (uint8_t)tx_len,
                                  s_ack_buf,
                                  (uint8_t)sizeof(s_ack_buf),
                                  &p2_res);
        p2_tot_cnt++;
        p2_m_us = p2_res.tail_margin_ticks / 4;
        if (h4_verify_chain_ack(&p2_res, p2_seq, false))
        {
            p2_ok = true;
            p2_ok_cnt++;
            if ((!has_margin) || (p2_m_us < min_m_us))
            {
                min_m_us = p2_m_us;
                has_margin = true;
            }
        }

        /* P4：+210.00 ms，仅余数 5 超帧验证确定性 LBT 忙中止发射。 */
        memset(&p4_res, 0, sizeof(p4_res));
        if (do_p4)
        {
            tx_len = h4_encode_test_agg(sf_idx,
                                        (uint8_t)((sf_idx + 0xC0U) & 0xFFU),
                                        false,
                                        s_tx_buf,
                                        sizeof(s_tx_buf));
            h4_wait_until_rat(p4_start - H4_RF_LEAD_50K_TICKS);
            (void)rf_slot_pipe_tx_ack(p4_ch,
                                      p4_start,
                                      true,
                                      s_tx_buf,
                                      (uint8_t)tx_len,
                                      s_ack_buf,
                                      (uint8_t)sizeof(s_ack_buf),
                                      &p4_res);
            busy_tot_cnt++;
            busy_ok = (p4_res.status == RF_SLOT_TX_LBT_BUSY) &&
                      (p4_res.tx_cmd_status == 0U);
            if (busy_ok)
            {
                busy_ok_cnt++;
            }
        }

        /* 空闲窗口：+260..+790 ms，集中打印延迟日志并释放 RF 进 Standby。 */
        h4_wait_until_rat(sf_anchor + H4_IDLE_OFFSET_TICKS);
        if (wbyp_log.pending)
        {
            h4_a_log_wbyp(&wbyp_log);
            wbyp_log.pending = false;
        }
        h4_a_log_sf(sf_idx,
                    p0_ok,
                    p0_m_us,
                    p0_res.ack_rssi_dbm,
                    p2_ok,
                    p2_m_us,
                    p2_res.lbt_cs_status);
        if (do_p4)
        {
            h4_a_log_busy(sf_idx,
                          busy_ok,
                          (uint16_t)p4_res.status,
                          p4_res.lbt_cs_status,
                          p4_res.tx_cmd_status);
        }
        if ((sf_idx % H4_SUM_INTERVAL_SF) == 0U)
        {
            rf_slot_get_stats(&stats_after);
            h4_a_log_sum(sf_idx,
                         p0_ok_cnt,
                         p0_tot_cnt,
                         p2_ok_cnt,
                         p2_tot_cnt,
                         busy_ok_cnt,
                         busy_tot_cnt,
                         wbyp_ok_cnt,
                         wbyp_tot_cnt,
                         has_margin ? min_m_us : 0,
                         max_wbyp_us,
                         max_sw_us,
                         stats_after.rf_errors);
        }
        rf_slot_yield();

        /* W_byp：+810.00 ms，每 3 超帧切换 SL-LRM 发送 51 B AGG_DATA。 */
        if (do_wbyp)
        {
            uint32_t sw_lrm_us = 0U;
            uint32_t sw_50k_us = 0U;
            uint32_t rtt_us;
            bool wbyp_ok;

            tx_len = h4_encode_test_agg(sf_idx,
                                        wbyp_seq,
                                        true,
                                        s_tx_buf,
                                        sizeof(s_tx_buf));
            h4_wait_until_rat(wbyp_start - H4_RF_LEAD_LRM_TICKS);
            rf_slot_get_stats(&stats_before);
            (void)rf_slot_wbyp_tx_ack(wbyp_ch,
                                      wbyp_start,
                                      s_tx_buf,
                                      (uint8_t)tx_len,
                                      s_ack_buf,
                                      (uint8_t)sizeof(s_ack_buf),
                                      &wbyp_res);
            rf_slot_get_stats(&stats_after);
            if (stats_after.phy_switches_lrm > stats_before.phy_switches_lrm)
            {
                sw_lrm_us = stats_after.last_phy_switch_ticks / 4U;
                if (sw_lrm_us > max_sw_us)
                {
                    max_sw_us = sw_lrm_us;
                }
            }

            wbyp_tot_cnt++;
            wbyp_ok = h4_verify_chain_ack(&wbyp_res, wbyp_seq, true);
            rtt_us = wbyp_res.wbyp_rtt_ticks / 4U;
            if (wbyp_ok)
            {
                wbyp_ok_cnt++;
                if (rtt_us > max_wbyp_us)
                {
                    max_wbyp_us = rtt_us;
                }
            }

            /* T_guard_sf 内切回 50k ch0，日志推迟至下一超帧空闲窗。 */
            rf_slot_get_stats(&stats_before);
            (void)rf_slot_prepare(RF_SLOT_PHY_50K, 0U);
            rf_slot_get_stats(&stats_after);
            if (stats_after.phy_switches_50k > stats_before.phy_switches_50k)
            {
                sw_50k_us = stats_after.last_phy_switch_ticks / 4U;
                if (sw_50k_us > max_sw_us)
                {
                    max_sw_us = sw_50k_us;
                }
            }

            wbyp_log.sf_idx = sf_idx;
            wbyp_log.pending = true;
            wbyp_log.ok = wbyp_ok;
            wbyp_log.rtt_us = rtt_us;
            wbyp_log.sw_lrm_us = sw_lrm_us;
            wbyp_log.sw_50k_us = sw_50k_us;
            wbyp_log.rssi_dbm = wbyp_res.ack_rssi_dbm;
        }

        sf_anchor = next_anchor;
        sf_idx++;

        now = rf_slot_get_rat_time();
        for (catchup = 0U; catchup < H4_MAX_CATCHUP_SF; catchup++)
        {
            if (TIME_BEFORE(now, sf_anchor))
            {
                break;
            }
            sf_anchor += RF_SLOT_SUPERFRAME_TICKS;
            sf_idx++;
        }

        /* 提前 4 ms 预锁 50k ch0，使 L0 以硬件 TRIG_ABSTIME 准点触发。 */
        if (TIME_BEFORE(rf_slot_get_rat_time(),
                        sf_anchor - H4_RF_LEAD_50K_TICKS))
        {
            h4_wait_until_rat(sf_anchor - H4_RF_LEAD_50K_TICKS);
        }
        (void)rf_slot_prepare(RF_SLOT_PHY_50K, 0U);
    }
}
#else
typedef struct
{
    uint32_t sf_idx;                                                           /* 记录所属超帧号 */
    bool pending;                                                              /* 是否有待打印 W_byp 日志 */
    bool ok;                                                                   /* W_byp 收帧与回 ACK 是否成功 */
    uint32_t sw_lrm_us;                                                        /* 50k->LRM 切换耗时（us） */
    uint32_t sw_50k_us;                                                        /* LRM->50k 切换耗时（us） */
    int8_t rssi_dbm;                                                           /* 接收帧 RSSI（dBm） */
} h4_b_wbyp_log_t;

typedef struct
{
    uint32_t sf_idx;                                                           /* 施加微调的超帧号 */
    bool pending;                                                              /* 是否有待打印微调日志 */
    uint8_t status;                                                            /* rtc_subsecinc_apply 返回状态 */
    uint32_t target;                                                           /* 目标 SUBSECINC 值 */
    uint32_t readback;                                                         /* 施加后回读值 */
} h4_b_trim_log_t;

static sync_rat_rtc_t s_sync;
static bool s_synced;
static bool s_need_p0_snap;
static uint8_t s_miss_streak;
static bool s_has_pending_subsecinc;
static uint32_t s_pending_subsecinc;

static void h4_b_log_acq(uint32_t sf_idx, int8_t rssi)
{
#if (CTM_ENABLE_UART_LOG != 0)
    h4_log_flush(snprintf(
        s_uart_buf,
        sizeof(s_uart_buf),
        "H4_B_ACQ sf=%lu rssi=%d\r\n",
        (unsigned long)sf_idx,
        (int)rssi));
#else
    (void)sf_idx;
    (void)rssi;
#endif
}

static void h4_b_log_sf(uint32_t sf_idx,
                        bool p0_ok,
                        int32_t p0_err,
                        int8_t p0_rssi,
                        bool p2_ok,
                        bool locked,
                        uint32_t subsecinc)
{
#if (CTM_ENABLE_UART_LOG != 0)
    h4_log_flush(snprintf(
        s_uart_buf,
        sizeof(s_uart_buf),
        "H4_B sf=%lu p0_ok=%u p0_err=%ld p0_rssi=%d "
        "p2_ok=%u lk=%u sub=0x%08lx\r\n",
        (unsigned long)sf_idx,
        p0_ok ? 1U : 0U,
        (long)p0_err,
        (int)p0_rssi,
        p2_ok ? 1U : 0U,
        locked ? 1U : 0U,
        (unsigned long)subsecinc));
#else
    (void)sf_idx;
    (void)p0_ok;
    (void)p0_err;
    (void)p0_rssi;
    (void)p2_ok;
    (void)locked;
    (void)subsecinc;
#endif
}

static void h4_b_log_wbyp(const h4_b_wbyp_log_t *log)
{
#if (CTM_ENABLE_UART_LOG != 0)
    h4_log_flush(snprintf(
        s_uart_buf,
        sizeof(s_uart_buf),
        "H4_B_WBYP sf=%lu ok=%u sw_lrm_us=%lu sw_50k_us=%lu rssi=%d\r\n",
        (unsigned long)log->sf_idx,
        log->ok ? 1U : 0U,
        (unsigned long)log->sw_lrm_us,
        (unsigned long)log->sw_50k_us,
        (int)log->rssi_dbm));
#else
    (void)log;
#endif
}

static void h4_b_log_trim(const h4_b_trim_log_t *log)
{
#if (CTM_ENABLE_UART_LOG != 0)
    h4_log_flush(snprintf(
        s_uart_buf,
        sizeof(s_uart_buf),
        "H4_B_RTC_TRIM sf=%lu st=%u target=0x%08lx rb=0x%08lx\r\n",
        (unsigned long)log->sf_idx,
        (unsigned int)log->status,
        (unsigned long)log->target,
        (unsigned long)log->readback));
#else
    (void)log;
#endif
}

static void h4_b_log_sum(uint32_t sf_idx,
                         uint32_t p0_ok,
                         uint32_t p0_tot,
                         uint32_t p2_ok,
                         uint32_t p2_tot,
                         uint32_t wbyp_ok,
                         uint32_t wbyp_tot,
                         int32_t max_abs_err,
                         uint32_t max_sw_us,
                         uint32_t rf_err)
{
#if (CTM_ENABLE_UART_LOG != 0)
    h4_log_flush(snprintf(
        s_uart_buf,
        sizeof(s_uart_buf),
        "H4_B_SUM sf=%lu p0=%lu/%lu p2=%lu/%lu wbyp=%lu/%lu "
        "max_err=%ld max_sw_us=%lu err=%lu\r\n",
        (unsigned long)sf_idx,
        (unsigned long)p0_ok,
        (unsigned long)p0_tot,
        (unsigned long)p2_ok,
        (unsigned long)p2_tot,
        (unsigned long)wbyp_ok,
        (unsigned long)wbyp_tot,
        (long)max_abs_err,
        (unsigned long)max_sw_us,
        (unsigned long)rf_err));
#else
    (void)sf_idx;
    (void)p0_ok;
    (void)p0_tot;
    (void)p2_ok;
    (void)p2_tot;
    (void)wbyp_ok;
    (void)wbyp_tot;
    (void)max_abs_err;
    (void)max_sw_us;
    (void)rf_err;
#endif
}

static bool h4_b_send_chain_ack(uint8_t batch_seq,
                                bool is_bypass,
                                int16_t phase_err_ticks)
{
    proto_chain_ack_t ack;
    size_t ack_len;

    ack.flow_ctrl = PROTO_FLOW_OK;
    ack.is_bypass_ack = is_bypass;
    ack.echo_batch_seq = batch_seq;
    ack.sched_ver = H4_SCHED_VER;
    ack.sync_level = sync_loop_level(&s_sync);
    ack.phase_err_ticks = phase_err_ticks;

    ack_len = proto_encode_chain_ack(&ack, s_ack_buf, sizeof(s_ack_buf));
    if (ack_len == 0U)
    {
        return false;
    }

    if (is_bypass)
    {
        return rf_slot_wbyp_tx_ack_reply(s_ack_buf, (uint8_t)ack_len, NULL);
    }
    return rf_slot_pipe_tx_ack_reply(s_ack_buf, (uint8_t)ack_len, NULL);
}

static void h4_run_board_b(void)
{
    static const uint8_t jam_payload[8] = {
        0xAAU, 0x55U, 0xAAU, 0x55U, 0xAAU, 0x55U, 0xAAU, 0x55U
    };
    uint32_t sf_anchor = 0U;
    uint32_t sf_idx = 0U;
    uint32_t p0_ok_cnt = 0U;
    uint32_t p0_tot_cnt = 0U;
    uint32_t p2_ok_cnt = 0U;
    uint32_t p2_tot_cnt = 0U;
    uint32_t wbyp_ok_cnt = 0U;
    uint32_t wbyp_tot_cnt = 0U;
    int32_t max_abs_err = 0;
    uint32_t max_sw_us = 0U;
    h4_b_wbyp_log_t wbyp_log;
    h4_b_trim_log_t trim_log;

    memset(&wbyp_log, 0, sizeof(wbyp_log));
    memset(&trim_log, 0, sizeof(trim_log));
    (void)sync_loop_init(&s_sync, false);
    s_synced = false;
    s_need_p0_snap = false;
    s_miss_streak = 0U;
    s_has_pending_subsecinc = false;
    s_pending_subsecinc = RTC_SUBSECINC_NOMINAL;

    for (;;)
    {
        rf_slot_rx_result_t rx_res;
        rf_slot_rx_result_t p0_rx;
        rf_slot_rx_result_t p2_rx;
        rf_slot_rx_result_t wbyp_rx;
        rf_slot_stats_t stats_before;
        rf_slot_stats_t stats_after;
        proto_area_bcn_t bcn;
        proto_agg_data_t agg_pkt;
        sync_step_output_t sync_out;
        uint32_t p0_start;
        uint32_t p2_start;
        uint32_t p4_start;
        uint32_t wbyp_start;
        uint32_t expected_p0_sfd;
        uint8_t p0_ch;
        uint8_t p2_ch;
        uint8_t p4_ch;
        uint8_t wbyp_ch;
        bool do_p4;
        bool do_wbyp;
        bool p0_ok = false;
        bool p2_ok = false;
        int32_t p0_err = 0;
        uint32_t catchup;
        uint32_t now;

        if (!s_synced)
        {
            (void)rf_slot_local_rx(0U,
                                   rf_slot_get_rat_time() + H4_ACQ_WINDOW_TICKS,
                                   s_rx_buf,
                                   (uint8_t)sizeof(s_rx_buf),
                                   &rx_res);
            if ((rx_res.status == RF_SLOT_RX_OK) &&
                proto_decode_area_bcn(s_rx_buf, rx_res.rx_len, &bcn) &&
                (bcn.area_id == H4_AREA_ID))
            {
                sf_idx = (uint32_t)bcn.sf_idx_epoch;
                sf_anchor = rx_res.rx_sfd_rat - H4_BCN_SFD_OFFSET_TICKS;
                s_synced = true;
                s_need_p0_snap = true;
                s_miss_streak = 0U;
                s_has_pending_subsecinc = false;
                wbyp_log.pending = false;
                trim_log.pending = false;
                rf_slot_yield();
                (void)rtc_subsecinc_reset_nominal();
                (void)sync_loop_init(&s_sync, false);
                h4_b_log_acq(sf_idx, rx_res.rx_rssi_dbm);
            }
            continue;
        }

        p0_start = sf_anchor + H4_P0_OFFSET_TICKS;
        p2_start = sf_anchor + H4_P2_OFFSET_TICKS;
        p4_start = sf_anchor + H4_P4_OFFSET_TICKS;
        wbyp_start = sf_anchor + H4_WBYP_OFFSET_TICKS;
        p0_ch = (uint8_t)(sf_idx & 3U);
        p2_ch = (uint8_t)((sf_idx + 1U) & 3U);
        p4_ch = (uint8_t)((sf_idx + 2U) & 3U);
        wbyp_ch = (uint8_t)(sf_idx & 3U);
        do_p4 = ((sf_idx % H4_P4_BUSY_SF_MOD) == H4_P4_BUSY_SF_REM);
        do_wbyp = proto_is_wbyp_superframe(sf_idx);

        /* P0：+90.00 ms，收 91 B AGG_DATA 并立即回 6 B CHAIN_ACK。 */
        h4_wait_until_rat(p0_start - H4_RF_LEAD_50K_TICKS);
        (void)rf_slot_pipe_rx_data(p0_ch,
                                   p0_start,
                                   s_rx_buf,
                                   (uint8_t)sizeof(s_rx_buf),
                                   &p0_rx);
        p0_tot_cnt++;
        if ((p0_rx.status == RF_SLOT_RX_OK) &&
            proto_decode_agg_data(s_rx_buf, p0_rx.rx_len, &agg_pkt) &&
            (agg_pkt.record_count == PROTO_AGG_MAX_RECORDS_50K))
        {
            int32_t abs_err;

            expected_p0_sfd = p0_start +
                              RF_SLOT_PRE_GUARD_TICKS +
                              H4_P0_TX_SFD_DELAY_TICKS;
            p0_err = TIME_DIFF(expected_p0_sfd, p0_rx.rx_sfd_rat);
            p0_ok = h4_b_send_chain_ack(agg_pkt.batch_seq,
                                        false,
                                        proto_clamp_phase_err_ticks(p0_err));
            if (p0_ok)
            {
                p0_ok_cnt++;
            }

            if (s_need_p0_snap)
            {
                sf_anchor = sync_loop_apply_phase_corr(sf_anchor, p0_err);
                s_need_p0_snap = false;
                (void)sync_loop_on_sync_verify(&s_sync, 0U, 0, &sync_out);
            }
            else
            {
                (void)sync_loop_on_calib(&s_sync,
                                         0U,
                                         proto_clamp_phase_err_ticks(p0_err),
                                         &sync_out);
                sf_anchor = sync_loop_apply_phase_corr(
                    sf_anchor,
                    sync_out.phase_corr_ticks);
                if (sync_out.subsecinc_updated)
                {
                    s_pending_subsecinc = sync_out.rtc_subsecinc;
                    s_has_pending_subsecinc = true;
                }
                abs_err = (p0_err < 0) ? -p0_err : p0_err;
                if (abs_err > max_abs_err)
                {
                    max_abs_err = abs_err;
                }
            }
            s_miss_streak = 0U;
        }
        else
        {
            s_miss_streak++;
        }

        /* P2：+150.00 ms，接收 S1 LBT 帧并立即回 6 B CHAIN_ACK。 */
        p2_start = sf_anchor + H4_P2_OFFSET_TICKS;
        h4_wait_until_rat(p2_start - H4_RF_LEAD_50K_TICKS);
        (void)rf_slot_pipe_rx_data(p2_ch,
                                   p2_start,
                                   s_rx_buf,
                                   (uint8_t)sizeof(s_rx_buf),
                                   &p2_rx);
        p2_tot_cnt++;
        if ((p2_rx.status == RF_SLOT_RX_OK) &&
            proto_decode_agg_data(s_rx_buf, p2_rx.rx_len, &agg_pkt) &&
            (agg_pkt.record_count == PROTO_AGG_MAX_RECORDS_50K))
        {
            p2_ok = h4_b_send_chain_ack(agg_pkt.batch_seq, false, 0);
            if (p2_ok)
            {
                p2_ok_cnt++;
            }
        }

        /* P4：+210.00 ms，仅余数 5 超帧发 5 ms 载波触发板 A LBT 忙。 */
        if (do_p4)
        {
            p4_start = sf_anchor + H4_P4_OFFSET_TICKS;
            h4_wait_until_rat(p4_start - H4_RF_LEAD_50K_TICKS);
            (void)rf_slot_local_send_bcn(p4_ch,
                                         p4_start + H4_P4_JAM_OFFSET_TICKS,
                                         true,
                                         jam_payload,
                                         (uint8_t)sizeof(jam_payload),
                                         H4_P4_JAM_PREAMBLE_MS);
        }

        /* 空闲窗口：集中输出延迟日志、释放 RF 并安全施加 SUBSECINC 微调。 */
        h4_wait_until_rat(sf_anchor + H4_IDLE_OFFSET_TICKS);
        if (wbyp_log.pending)
        {
            h4_b_log_wbyp(&wbyp_log);
            wbyp_log.pending = false;
        }
        if (trim_log.pending)
        {
            h4_b_log_trim(&trim_log);
            trim_log.pending = false;
        }
        h4_b_log_sf(sf_idx,
                    p0_ok,
                    p0_err,
                    p0_rx.rx_rssi_dbm,
                    p2_ok,
                    sync_loop_is_locked(&s_sync),
                    rtc_subsecinc_read());
        if ((sf_idx % H4_SUM_INTERVAL_SF) == 0U)
        {
            rf_slot_get_stats(&stats_after);
            h4_b_log_sum(sf_idx,
                         p0_ok_cnt,
                         p0_tot_cnt,
                         p2_ok_cnt,
                         p2_tot_cnt,
                         wbyp_ok_cnt,
                         wbyp_tot_cnt,
                         max_abs_err,
                         max_sw_us,
                         stats_after.rf_errors);
        }

        rf_slot_yield();
        if (s_has_pending_subsecinc)
        {
            rtc_subsecinc_status_t trim_st;

            trim_st = rtc_subsecinc_apply(s_pending_subsecinc);
            trim_log.sf_idx = sf_idx;
            trim_log.pending = true;
            trim_log.status = (uint8_t)trim_st;
            trim_log.target = s_pending_subsecinc;
            trim_log.readback = rtc_subsecinc_read();
            s_has_pending_subsecinc = false;
        }

        /* W_byp：+810.00 ms，每 3 超帧切 SL-LRM 收 51 B 帧并回旁路 ACK。 */
        if (do_wbyp)
        {
            uint32_t sw_lrm_us = 0U;
            uint32_t sw_50k_us = 0U;
            bool wbyp_ok = false;

            wbyp_start = sf_anchor + H4_WBYP_OFFSET_TICKS;
            h4_wait_until_rat(wbyp_start - H4_RF_LEAD_LRM_TICKS);
            rf_slot_get_stats(&stats_before);
            (void)rf_slot_wbyp_rx_data(wbyp_ch,
                                       wbyp_start,
                                       s_rx_buf,
                                       (uint8_t)sizeof(s_rx_buf),
                                       &wbyp_rx);
            rf_slot_get_stats(&stats_after);
            if (stats_after.phy_switches_lrm > stats_before.phy_switches_lrm)
            {
                sw_lrm_us = stats_after.last_phy_switch_ticks / 4U;
                if (sw_lrm_us > max_sw_us)
                {
                    max_sw_us = sw_lrm_us;
                }
            }

            wbyp_tot_cnt++;
            if ((wbyp_rx.status == RF_SLOT_RX_OK) &&
                proto_decode_agg_data(s_rx_buf, wbyp_rx.rx_len, &agg_pkt) &&
                (agg_pkt.record_count == PROTO_AGG_MAX_RECORDS_LRM))
            {
                wbyp_ok = h4_b_send_chain_ack(agg_pkt.batch_seq, true, 0);
                if (wbyp_ok)
                {
                    wbyp_ok_cnt++;
                }
            }

            /* T_guard_sf 内切回 50k ch0，日志推迟至下一超帧空闲窗。 */
            rf_slot_get_stats(&stats_before);
            (void)rf_slot_prepare(RF_SLOT_PHY_50K, 0U);
            rf_slot_get_stats(&stats_after);
            if (stats_after.phy_switches_50k > stats_before.phy_switches_50k)
            {
                sw_50k_us = stats_after.last_phy_switch_ticks / 4U;
                if (sw_50k_us > max_sw_us)
                {
                    max_sw_us = sw_50k_us;
                }
            }

            wbyp_log.sf_idx = sf_idx;
            wbyp_log.pending = true;
            wbyp_log.ok = wbyp_ok;
            wbyp_log.sw_lrm_us = sw_lrm_us;
            wbyp_log.sw_50k_us = sw_50k_us;
            wbyp_log.rssi_dbm = wbyp_rx.rx_rssi_dbm;
        }

        if (sync_loop_tick(&s_sync, 1U) ||
            (s_miss_streak >= H4_MAX_MISS_STREAK) ||
            ((!s_need_p0_snap) && (!sync_loop_is_locked(&s_sync))))
        {
            s_synced = false;
            s_has_pending_subsecinc = false;
            rf_slot_yield();
            (void)rtc_subsecinc_reset_nominal();
            continue;
        }

        sf_anchor += RF_SLOT_SUPERFRAME_TICKS;
        sf_idx++;

        now = rf_slot_get_rat_time();
        for (catchup = 0U; catchup < H4_MAX_CATCHUP_SF; catchup++)
        {
            if (TIME_BEFORE(now, sf_anchor))
            {
                break;
            }
            (void)sync_loop_tick(&s_sync, 1U);
            sf_anchor += RF_SLOT_SUPERFRAME_TICKS;
            sf_idx++;
        }
    }
}
#endif

void h4_bench_task_run(void)
{
    h4_log_open();
    while (!rf_slot_init())
    {
        h4_log_error("H4_INIT_FAIL\r\n");
        h4_sleep_ms(H4_INIT_RETRY_SLEEP_MS);
    }

    /* 写入 RTCSUBSECINC 前必须释放 RF 核并确保射频处于空闲态。 */
    rf_slot_yield();
    h4_run_rtc_selftest((CTM_H4_ROLE == 0U) ? 'A' : 'B');

#if (CTM_H4_ROLE == 0)
    h4_run_board_a();
#else
    h4_run_board_b();
#endif
}
