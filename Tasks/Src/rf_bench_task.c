#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include <ti/drivers/UART.h>

#include "Board.h"
#include "ntc.h"
#include "proto_v3.h"
#include "rf_link.h"
#include "time_wrap.h"

/* H2 bench RF and timing parameters (4 MHz RAT, ch0 = 433.20 MHz). */
#define RF_BENCH_CHANNEL                0U
#define RF_BENCH_TICKS_PER_US           4U
#define RF_BENCH_SF_TICKS               4000000U
#define RF_BENCH_AREA_ID                1U
#define RF_BENCH_SENSOR_ID              1U
#define RF_BENCH_SLOT_ID                0U
#define RF_BENCH_OCCUPIED_MASK          0x0001U
#define RF_BENCH_SCHED_VER              1U
#define RF_BENCH_FREE_L2_OFFSET         1U
#define RF_BENCH_SAMPLE_TEMP_CENTI_C    2500
#define RF_BENCH_SAMPLE_HUM_CENTI_PCT   0U

/* H2-2 long-preamble sniff parameters. */
#define RF_BENCH_SNIFF_WIN_MS           265U
#define RF_BENCH_SNIFF_LEAD_MS          120U
#define RF_BENCH_SNIFF_ROUNDS           10U

/* H2-1 chained TX-then-RX parameters (5 superframes x 20 frames = 100). */
#define RF_BENCH_TXRX_SFS               5U
#define RF_BENCH_TXRX_PER_SF            20U
#define RF_BENCH_TXRX_TOTAL             (RF_BENCH_TXRX_SFS * RF_BENCH_TXRX_PER_SF)
#define RF_BENCH_TXRX_START_TICKS       160000U
#define RF_BENCH_TXRX_STEP_TICKS        160000U
#define RF_BENCH_TXRX_TIMEOUT_MS        20U

/* Relay listen window inside each 1000 ms superframe. */
#define RF_BENCH_RX_WINDOW_MS           960U

/* 8.40 ms preamble + 0.64 ms 32-bit sync word = 9.04 ms @ 4 MHz RAT. */
#define RF_BENCH_BCN_SFD_OFFSET_TICKS   36160U
#define RF_BENCH_SF_GUARD_TICKS         80000U

/* Sleep guard parameters for precise 4 MHz RAT wakeup. */
#define RF_BENCH_SLEEP_GUARD_TICKS      16000U
#define RF_BENCH_SLEEP_MARGIN_TICKS     12000U
#define RF_BENCH_MAX_SLEEP_US           200000U

/* H2 pass thresholds. */
#define RF_BENCH_RTT_LIMIT_US           10000U
#define RF_BENCH_JITTER_LIMIT_US        100U

#define RF_BENCH_UART_BUF_SIZE          160U
#define RF_BENCH_STANDBY_PERIOD_S       10U                                    /* H1-B Standby 采样间隔（秒） */
#define RF_BENCH_RX_ERR_BACKOFF_US      1000U                                  /* 异常接收退避（微秒） */

/* Static buffers keep 1536 B task stack free of large frames and strings. */
static char bench_uart_buf[RF_BENCH_UART_BUF_SIZE];
static uint8_t bench_tx_buf[RF_LINK_MAX_PAYLOAD];
static uint8_t bench_rx_buf[RF_LINK_MAX_PAYLOAD];

static UART_Handle bench_uart_open(void)
{
    UART_Params params;

    UART_init();
    UART_Params_init(&params);
    params.writeDataMode = UART_DATA_BINARY;
    params.baudRate = 115200;

    return UART_open(Board_UART0, &params);
}

static void bench_uart_send(UART_Handle uart, const char *text)
{
    if (uart != NULL && text != NULL)
    {
        (void)UART_write(uart, text, strlen(text));
    }
}

static void bench_uart_log_formatted(UART_Handle uart, int length)
{
    if (length > 0 && (size_t)length < sizeof(bench_uart_buf))
    {
        bench_uart_send(uart, bench_uart_buf);
    }
}

static void bench_park_on_error(UART_Handle uart, const char *msg)
{
    bench_uart_send(uart, msg);
    for (;;)
    {
        (void)sleep(1U);
    }
}

static void bench_wait_until_rat(uint32_t target_tick, bool yield_rf)
{
    uint32_t now;
    uint32_t rem_ticks;
    uint32_t sleep_us;
    bool yielded = false;

    for (;;)
    {
        now = rf_link_get_rat_time();
        if (!TIME_BEFORE(now, target_tick))
        {
            break;
        }

        rem_ticks = TIME_ELAPSED(target_tick, now);
        if (rem_ticks > RF_BENCH_SLEEP_GUARD_TICKS)
        {
            if (yield_rf && !yielded)
            {
                rf_link_yield();
                yielded = true;
            }
            sleep_us = (rem_ticks - RF_BENCH_SLEEP_MARGIN_TICKS) /
                       RF_BENCH_TICKS_PER_US;
            if (sleep_us > RF_BENCH_MAX_SLEEP_US)
            {
                sleep_us = RF_BENCH_MAX_SLEEP_US;
            }
            if (sleep_us > 0U)
            {
                (void)usleep(sleep_us);
            }
        }
    }
}

static void bench_run_sniff_phase(UART_Handle uart, uint32_t *exp_sfd_out)
{
    proto_area_bcn_t bcn;
    rf_link_sniff_stats_t round_stats;
    rf_link_sniff_stats_t total_stats;
    uint32_t exp_sfd;
    uint32_t prev_sfd;
    uint32_t target_sfd;
    uint32_t win_start;
    uint32_t sfd_ts;
    uint32_t dt_us;
    uint32_t dt_min_us = 0U;
    uint32_t dt_max_us = 0U;
    uint32_t dt_cnt = 0U;
    uint32_t jitter_us = 0U;
    int32_t rssi_sum = 0;
    int avg_rssi = 0;
    uint8_t sniff_ok = 0U;
    uint8_t k;
    int8_t rssi = 0;
    int rx_len;
    int log_len;
    bool prev_valid;
    bool passed;

    memset(&total_stats, 0, sizeof(total_stats));

    /* Cold capture loop over 265 ms sniff segments until first AREA_BCN. */
    for (;;)
    {
        rx_len = rf_link_rx_sniff(bench_rx_buf,
                                  (uint8_t)sizeof(bench_rx_buf),
                                  RF_BENCH_SNIFF_WIN_MS,
                                  RF_LINK_SNIFF_RSSI_THR_DEFAULT,
                                  &rssi,
                                  &sfd_ts);
        if (rx_len == (int)PROTO_AREA_BCN_LEN &&
            proto_decode_area_bcn(bench_rx_buf, (size_t)rx_len, &bcn))
        {
            break;
        }
        bench_uart_send(uart, "[A] Waiting for AREA_BCN...\r\n");
        rf_link_yield();
    }

    exp_sfd = sfd_ts;
    prev_sfd = sfd_ts;
    prev_valid = true;

    log_len = snprintf(bench_uart_buf,
                       sizeof(bench_uart_buf),
                       "[A] LOCK AREA_BCN sf=%u rssi=%d\r\n",
                       (unsigned int)bcn.sf_idx_epoch,
                       (int)rssi);
    bench_uart_log_formatted(uart, log_len);

    for (k = 1U; k <= RF_BENCH_SNIFF_ROUNDS; k++)
    {
        target_sfd = exp_sfd + RF_BENCH_SF_TICKS;
        win_start = target_sfd -
                    (RF_BENCH_SNIFF_LEAD_MS * RF_LINK_RAT_TICKS_PER_MS);
        bench_wait_until_rat(win_start, true);

        rx_len = rf_link_rx_sniff(bench_rx_buf,
                                  (uint8_t)sizeof(bench_rx_buf),
                                  RF_BENCH_SNIFF_WIN_MS,
                                  RF_LINK_SNIFF_RSSI_THR_DEFAULT,
                                  &rssi,
                                  &sfd_ts);
        rf_link_get_last_sniff_stats(&round_stats);
        total_stats.total_steps += round_stats.total_steps;
        total_stats.done_ok += round_stats.done_ok;
        total_stats.done_idle += round_stats.done_idle;
        total_stats.done_idle_timeout += round_stats.done_idle_timeout;
        total_stats.done_rx_timeout += round_stats.done_rx_timeout;
        total_stats.done_ended_empty += round_stats.done_ended_empty;
        total_stats.done_err += round_stats.done_err;
        total_stats.last_status = round_stats.last_status;
        if (rx_len == (int)PROTO_AREA_BCN_LEN &&
            proto_decode_area_bcn(bench_rx_buf, (size_t)rx_len, &bcn))
        {
            sniff_ok++;
            rssi_sum += (int32_t)rssi;
            if (prev_valid)
            {
                dt_us = TIME_ELAPSED(sfd_ts, prev_sfd) /
                        RF_BENCH_TICKS_PER_US;
                if (dt_cnt == 0U || dt_us < dt_min_us)
                {
                    dt_min_us = dt_us;
                }
                if (dt_cnt == 0U || dt_us > dt_max_us)
                {
                    dt_max_us = dt_us;
                }
                dt_cnt++;
                log_len = snprintf(bench_uart_buf,
                                   sizeof(bench_uart_buf),
                                   "[A] SNIFF %u/%u HIT sf=%u rssi=%d dt=%luus\r\n",
                                   (unsigned int)k,
                                   (unsigned int)RF_BENCH_SNIFF_ROUNDS,
                                   (unsigned int)bcn.sf_idx_epoch,
                                   (int)rssi,
                                   (unsigned long)dt_us);
            }
            else
            {
                log_len = snprintf(bench_uart_buf,
                                   sizeof(bench_uart_buf),
                                   "[A] SNIFF %u/%u HIT sf=%u rssi=%d dt=NA\r\n",
                                   (unsigned int)k,
                                   (unsigned int)RF_BENCH_SNIFF_ROUNDS,
                                   (unsigned int)bcn.sf_idx_epoch,
                                   (int)rssi);
            }
            prev_sfd = sfd_ts;
            exp_sfd = sfd_ts;
            prev_valid = true;
            bench_uart_log_formatted(uart, log_len);
        }
        else
        {
            exp_sfd = target_sfd;
            prev_valid = false;
            log_len = snprintf(bench_uart_buf,
                               sizeof(bench_uart_buf),
                               "[A] SNIFF %u/%u MISS\r\n",
                               (unsigned int)k,
                               (unsigned int)RF_BENCH_SNIFF_ROUNDS);
            bench_uart_log_formatted(uart, log_len);
            log_len = snprintf(bench_uart_buf,
                               sizeof(bench_uart_buf),
                               "[DIAG] SNIFF_MISS k=%u steps=%lu idle=%lu "
                               "ito=%lu rxto=%lu end0=%lu err=%lu "
                               "last=0x%04X\r\n",
                               (unsigned int)k,
                               (unsigned long)round_stats.total_steps,
                               (unsigned long)round_stats.done_idle,
                               (unsigned long)round_stats.done_idle_timeout,
                               (unsigned long)round_stats.done_rx_timeout,
                               (unsigned long)round_stats.done_ended_empty,
                               (unsigned long)round_stats.done_err,
                               (unsigned int)round_stats.last_status);
            bench_uart_log_formatted(uart, log_len);
        }
    }

    if (sniff_ok > 0U)
    {
        avg_rssi = (int)(rssi_sum / (int32_t)sniff_ok);
    }
    if (dt_cnt > 0U)
    {
        jitter_us = dt_max_us - dt_min_us;
    }

    passed = (sniff_ok == RF_BENCH_SNIFF_ROUNDS) &&
             (dt_cnt > 0U) &&
             (jitter_us <= RF_BENCH_JITTER_LIMIT_US);

    log_len = snprintf(bench_uart_buf,
                       sizeof(bench_uart_buf),
                       "[H2-2 SUMMARY] sniff=%u/10 avg_rssi=%d dt_min=%luus "
                       "dt_max=%luus jitter=%luus => %s\r\n",
                       (unsigned int)sniff_ok,
                       avg_rssi,
                       (unsigned long)dt_min_us,
                       (unsigned long)dt_max_us,
                       (unsigned long)jitter_us,
                       passed ? "PASS" : "FAIL");
    bench_uart_log_formatted(uart, log_len);
    log_len = snprintf(bench_uart_buf,
                       sizeof(bench_uart_buf),
                       "[DIAG] H2-2_STATS steps=%lu ok=%lu idle=%lu "
                       "ito=%lu rxto=%lu end0=%lu err=%lu\r\n",
                       (unsigned long)total_stats.total_steps,
                       (unsigned long)total_stats.done_ok,
                       (unsigned long)total_stats.done_idle,
                       (unsigned long)total_stats.done_idle_timeout,
                       (unsigned long)total_stats.done_rx_timeout,
                       (unsigned long)total_stats.done_ended_empty,
                       (unsigned long)total_stats.done_err);
    bench_uart_log_formatted(uart, log_len);

    *exp_sfd_out = exp_sfd;
}

static void bench_run_txrx_phase(UART_Handle uart,
                                 uint32_t exp_sfd,
                                 uint16_t *tx_seq12)
{
    proto_s_data_t s_data;
    proto_s_ack_t ack;
    uint32_t cur_sf;
    uint32_t slot_tick;
    uint32_t t0;
    uint32_t t1;
    uint32_t ack_sfd_ts = 0U;
    uint32_t rtt_us;
    uint32_t rtt_min_us = 0U;
    uint32_t rtt_max_us = 0U;
    uint32_t rtt_sum_us = 0U;
    uint32_t rtt_avg_us = 0U;
    uint32_t sfd_off_us;
    uint32_t sfd_min_us = 0U;
    uint32_t sfd_max_us = 0U;
    uint32_t sfd_jitter_us = 0U;
    int32_t ack_rssi_sum = 0;
    int avg_rssi = 0;
    uint8_t sf;
    uint8_t j;
    uint8_t sent_cnt = 0U;
    uint8_t ok_cnt = 0U;
    int8_t ack_rssi = 0;
    size_t tx_len;
    int ret;
    int log_len;
    bool passed;

    cur_sf = (exp_sfd - RF_BENCH_BCN_SFD_OFFSET_TICKS) + RF_BENCH_SF_TICKS;
    if (TIME_AFTER_EQ(rf_link_get_rat_time(),
                      cur_sf + RF_BENCH_SF_GUARD_TICKS))
    {
        cur_sf += RF_BENCH_SF_TICKS;
    }

    for (sf = 0U; sf < RF_BENCH_TXRX_SFS; sf++)
    {
        for (j = 0U; j < RF_BENCH_TXRX_PER_SF; j++)
        {
            slot_tick = cur_sf +
                        RF_BENCH_TXRX_START_TICKS +
                        ((uint32_t)j * RF_BENCH_TXRX_STEP_TICKS);
            bench_wait_until_rat(slot_tick, false);

            s_data.slot_id = RF_BENCH_SLOT_ID;
            s_data.is_l2_retry = false;
            s_data.record.area_id = RF_BENCH_AREA_ID;
            s_data.record.sensor_id = RF_BENCH_SENSOR_ID;
            s_data.record.temp_centi_c = RF_BENCH_SAMPLE_TEMP_CENTI_C;
            s_data.record.hum_centi_pct = RF_BENCH_SAMPLE_HUM_CENTI_PCT;
            s_data.record.seq12 = *tx_seq12;
            s_data.record.age4 = 0U;

            tx_len = proto_encode_s_data(&s_data,
                                         bench_tx_buf,
                                         sizeof(bench_tx_buf));
            if (tx_len == PROTO_S_DATA_LEN)
            {
                t0 = rf_link_get_rat_time();
                ret = rf_link_tx_then_rx(bench_tx_buf,
                                         (uint8_t)tx_len,
                                         bench_rx_buf,
                                         (uint8_t)sizeof(bench_rx_buf),
                                         RF_BENCH_TXRX_TIMEOUT_MS,
                                         &ack_rssi,
                                         &ack_sfd_ts);
                t1 = rf_link_get_rat_time();

                if (ret == (int)PROTO_S_ACK_LEN &&
                    proto_decode_s_ack(bench_rx_buf, (size_t)ret, &ack) &&
                    ack.slot_id == RF_BENCH_SLOT_ID &&
                    ack.echo_seq_low == (uint8_t)(*tx_seq12 & 0xFFU))
                {
                    rtt_us = TIME_ELAPSED(t1, t0) / RF_BENCH_TICKS_PER_US;
                    sfd_off_us = TIME_ELAPSED(ack_sfd_ts, t0) /
                                 RF_BENCH_TICKS_PER_US;
                    if (ok_cnt == 0U || rtt_us < rtt_min_us)
                    {
                        rtt_min_us = rtt_us;
                    }
                    if (ok_cnt == 0U || rtt_us > rtt_max_us)
                    {
                        rtt_max_us = rtt_us;
                    }
                    if (ok_cnt == 0U || sfd_off_us < sfd_min_us)
                    {
                        sfd_min_us = sfd_off_us;
                    }
                    if (ok_cnt == 0U || sfd_off_us > sfd_max_us)
                    {
                        sfd_max_us = sfd_off_us;
                    }
                    rtt_sum_us += rtt_us;
                    ack_rssi_sum += (int32_t)ack_rssi;
                    ok_cnt++;
                }
            }

            *tx_seq12 = (uint16_t)((*tx_seq12 + 1U) & PROTO_SEQ12_MASK);
            sent_cnt++;
        }

        log_len = snprintf(bench_uart_buf,
                           sizeof(bench_uart_buf),
                           "[A] TXRX %u/100 ok=%u\r\n",
                           (unsigned int)sent_cnt,
                           (unsigned int)ok_cnt);
        bench_uart_log_formatted(uart, log_len);

        cur_sf += RF_BENCH_SF_TICKS;
    }

    if (ok_cnt > 0U)
    {
        rtt_avg_us = rtt_sum_us / (uint32_t)ok_cnt;
        sfd_jitter_us = sfd_max_us - sfd_min_us;
        avg_rssi = (int)(ack_rssi_sum / (int32_t)ok_cnt);
    }

    passed = (ok_cnt == RF_BENCH_TXRX_TOTAL) &&
             (rtt_max_us < RF_BENCH_RTT_LIMIT_US);

    log_len = snprintf(bench_uart_buf,
                       sizeof(bench_uart_buf),
                       "[H2-1 SUMMARY] ok=%u/100 rtt_min=%luus rtt_avg=%luus "
                       "rtt_max=%luus sfd_jitter=%luus avg_rssi=%d => %s\r\n",
                       (unsigned int)ok_cnt,
                       (unsigned long)rtt_min_us,
                       (unsigned long)rtt_avg_us,
                       (unsigned long)rtt_max_us,
                       (unsigned long)sfd_jitter_us,
                       avg_rssi,
                       passed ? "PASS" : "FAIL");
    bench_uart_log_formatted(uart, log_len);
}

void *rf_bench_board_a_task(void *arg)
{
    UART_Handle uart;
    uint32_t exp_sfd = 0U;
    uint16_t tx_seq12 = 0U;

    (void)arg;
    uart = bench_uart_open();

    if (!rf_link_init() || !rf_link_set_channel(RF_BENCH_CHANNEL))
    {
        bench_park_on_error(uart, "[H2_BOARD_A] RF init/channel failed\r\n");
    }

    bench_uart_send(uart,
                    "[H2_BOARD_A] Sensor bench ready: ch0=433.20MHz\r\n");

    for (;;)
    {
        bench_run_sniff_phase(uart, &exp_sfd);
        bench_run_txrx_phase(uart, exp_sfd, &tx_seq12);
        rf_link_yield();
        (void)sleep(2U);
    }
}

void *rf_bench_board_b_task(void *arg)
{
    UART_Handle uart;
    proto_area_bcn_t bcn;
    proto_s_data_t s_data;
    proto_s_ack_t ack;
    uint32_t sf_start;
    uint32_t sf_next;
    uint32_t rx_deadline;
    uint32_t now;
    uint32_t rem_ticks;
    uint32_t rem_ms;
    uint32_t sf_rx_cnt;
    uint32_t total_rx_cnt = 0U;
    uint32_t total_ack_cnt = 0U;
    uint32_t rx_sfd_ts = 0U;
    uint16_t sf_idx = 0U;
    int8_t rx_rssi = 0;
    int8_t last_rssi = 0;
    size_t bcn_len;
    size_t ack_len;
    int rx_len;
    int log_len;
    bool bcn_ok;
    bool ack_ok;

    (void)arg;
    uart = bench_uart_open();

    if (!rf_link_init() || !rf_link_set_channel(RF_BENCH_CHANNEL))
    {
        bench_park_on_error(uart, "[H2_BOARD_B] RF init/channel failed\r\n");
    }

    bench_uart_send(uart,
                    "[H2_BOARD_B] Relay bench ready: ch0=433.20MHz, "
                    "1000ms SF, 8ms BCN\r\n");

    sf_start = rf_link_get_rat_time();

    for (;;)
    {
        bcn.join_permit = true;
        bcn.area_id = RF_BENCH_AREA_ID;
        bcn.sf_idx_epoch = sf_idx;
        bcn.occupied_mask = RF_BENCH_OCCUPIED_MASK;
        bcn.sched_ver = RF_BENCH_SCHED_VER;
        bcn.free_l2_offset = RF_BENCH_FREE_L2_OFFSET;
        bcn.rtc_stamp = (uint16_t)(sf_start >> 16U);

        bcn_len = proto_encode_area_bcn(&bcn,
                                        bench_tx_buf,
                                        sizeof(bench_tx_buf));
        bcn_ok = (bcn_len == PROTO_AREA_BCN_LEN) &&
                 rf_link_send_long_preamble(bench_tx_buf,
                                            (uint8_t)bcn_len,
                                            RF_LINK_LONG_PREAMBLE_MS);

        rx_deadline = sf_start +
                      (RF_BENCH_RX_WINDOW_MS * RF_LINK_RAT_TICKS_PER_MS);
        sf_next = sf_start + RF_BENCH_SF_TICKS;
        sf_rx_cnt = 0U;

        for (;;)
        {
            now = rf_link_get_rat_time();
            if (!TIME_BEFORE(now, rx_deadline))
            {
                break;
            }
            rem_ticks = TIME_ELAPSED(rx_deadline, now);
            rem_ms = rem_ticks / RF_LINK_RAT_TICKS_PER_MS;
            if (rem_ms == 0U)
            {
                break;
            }

            rx_len = rf_link_recv_ts(bench_rx_buf,
                                     (uint8_t)sizeof(bench_rx_buf),
                                     rem_ms,
                                     &rx_rssi,
                                     &rx_sfd_ts);
            (void)rx_sfd_ts;

            if (rx_len == 0)
            {
                break;
            }
            if (rx_len < 0)
            {
                (void)usleep(RF_BENCH_RX_ERR_BACKOFF_US);
                continue;
            }

            if (rx_len == (int)PROTO_S_DATA_LEN &&
                proto_decode_s_data(bench_rx_buf, (size_t)rx_len, &s_data))
            {
                /* Reply immediately without UART I/O in RX-to-TX turn. */
                ack.slot_id = s_data.slot_id;
                ack.rejoin_req = false;
                ack.echo_seq_low = (uint8_t)(s_data.record.seq12 & 0xFFU);
                ack.assigned_subslot = 0U;
                ack.phase_err_ticks = 0;

                ack_len = proto_encode_s_ack(&ack,
                                             bench_tx_buf,
                                             sizeof(bench_tx_buf));
                ack_ok = (ack_len == PROTO_S_ACK_LEN) &&
                         rf_link_send(bench_tx_buf, (uint8_t)ack_len);

                sf_rx_cnt++;
                total_rx_cnt++;
                if (ack_ok)
                {
                    total_ack_cnt++;
                }
                last_rssi = rx_rssi;
            }
        }

        log_len = snprintf(bench_uart_buf,
                           sizeof(bench_uart_buf),
                           "[B] sf=%u bcn=%s sf_rx=%lu total_rx=%lu "
                           "total_ack=%lu rssi=%d\r\n",
                           (unsigned int)sf_idx,
                           bcn_ok ? "OK" : "ERR",
                           (unsigned long)sf_rx_cnt,
                           (unsigned long)total_rx_cnt,
                           (unsigned long)total_ack_cnt,
                           (int)last_rssi);
        bench_uart_log_formatted(uart, log_len);

        if (TIME_BEFORE(rf_link_get_rat_time(), sf_next))
        {
            bench_wait_until_rat(sf_next, false);
            sf_start = sf_next;
        }
        else
        {
            sf_start = rf_link_get_rat_time();
        }
        sf_idx++;
    }
}

void *rf_bench_standby_task(void *arg)
{
    int32_t temperature;

    (void)arg;

    /* H1-B 专测：关闭 UART，使能 NTC 与 RF_open 后立刻 yield 进入 Standby。 */
    if (!ntc_init() || !rf_link_init() || !rf_link_set_channel(RF_BENCH_CHANNEL))
    {
        for (;;)
        {
            (void)sleep(RF_BENCH_STANDBY_PERIOD_S);
        }
    }

    rf_link_yield();

    for (;;)
    {
        (void)ntc_read(&temperature);
        rf_link_yield();
        (void)sleep(RF_BENCH_STANDBY_PERIOD_S);
    }
}
