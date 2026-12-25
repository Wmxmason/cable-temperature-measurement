#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <ti/sysbios/knl/Clock.h>
#include <ti/sysbios/knl/Task.h>

#include "Board.h"
#include "h3_relay_stub_task.h"
#include "proto_v3.h"
#include "rf_link.h"
#include "sensor_fsm.h"
#include "time_wrap.h"

#if (CTM_ENABLE_UART_LOG != 0)
#include <stdio.h>
#include <ti/drivers/UART.h>
#endif

/* H3 超帧窗口与对齐常量（4 MHz RAT，1 tick = 0.25 us）。 */
#define H3_START_DELAY_TICKS            40000U                                 /* 首次超帧启动提前量（10 ms） */
#define H3_L1_WIN_START_TICKS           (14U * RF_LINK_RAT_TICKS_PER_MS)       /* L1 监听窗起点（+14 ms） */
#define H3_L1_WIN_END_TICKS             (54U * RF_LINK_RAT_TICKS_PER_MS)       /* L1 监听窗终点（+54 ms） */
#define H3_L2_WIN_START_TICKS           (54U * RF_LINK_RAT_TICKS_PER_MS)       /* L2 监听窗起点（+54 ms） */
#define H3_L2_WIN_END_TICKS             (94U * RF_LINK_RAT_TICKS_PER_MS)       /* L2 监听窗终点（+94 ms） */
#define H3_POST_WLOCAL_TICKS            (95U * RF_LINK_RAT_TICKS_PER_MS)       /* 日志刷新起点（+95 ms） */
#define H3_SLEEP_COARSE_GUARD_TICKS     24000                                  /* 粗休眠阈值（6.0 ms） */
#define H3_SLEEP_COARSE_MARGIN_TICKS    16000U                                 /* 粗休眠提前量（4.0 ms） */
#define H3_SLEEP_FINE_GUARD_TICKS       4000                                   /* 细休眠阈值（1.0 ms） */
#define H3_SLEEP_FINE_MARGIN_TICKS      2000U                                  /* 细休眠提前量（0.5 ms） */
#define H3_SLEEP_MAX_MS                 1000U                                  /* 单次休眠上限（1 s） */
#define H3_FINAL_ALIGN_MAX_SPINS        20000U                                 /* 末段精对齐自旋上限 */
#define H3_MAX_RX_PER_WINDOW            4U                                     /* 单窗口最多接收帧数 */
#define H3_INIT_RETRY_SLEEP_MS          1000U                                  /* 初始化失败退避休眠（1 s） */
#define H3_HB_INTERVAL_SF               10U                                    /* 心跳日志周期（10 超帧） */
#define H3_SCHED_VER                    1U                                     /* 固定排程版本号 */
#define H3_FREE_L2_OFFSET               1U                                     /* 下一空闲 L2 超帧偏移 */
#define H3_UART_BUF_SIZE                192U                                   /* UART 静态行缓冲字节数 */

typedef struct
{
    bool occupied;                                                             /* 槽位是否已配对占用 */
    uint16_t sensor_id;                                                        /* 已配对传感器编号 */
    uint8_t sf_nom;                                                            /* 标称 L1 上报超帧号 */
    uint32_t l1_rx_count;                                                      /* 累计收到 L1 数据帧数 */
    uint32_t l2_rx_count;                                                      /* 累计收到 L2 数据帧数 */
    uint32_t dropped_l1_ack;                                                   /* 累计人为丢弃 L1 ACK 数 */
    bool has_last_seq;                                                         /* 最近序号是否有效 */
    uint16_t last_seq12;                                                       /* 最近接收 seq12 */
    int16_t last_temp_centi_c;                                                 /* 最近接收温度（0.01 C） */
} h3_slot_t;

typedef enum
{
    H3_EVT_NONE = 0U,                                                          /* 无事件 */
    H3_EVT_L1_RX = 1U,                                                         /* L1 正常接收并已回 ACK */
    H3_EVT_L1_DROP = 2U,                                                       /* L1 测试丢弃 ACK */
    H3_EVT_L1_REJOIN = 3U,                                                     /* L1 未登记要求重入网 */
    H3_EVT_JOIN = 4U,                                                          /* L2 处理入网请求 */
    H3_EVT_L2_RX = 5U,                                                         /* L2 正常接收并已回 ACK */
    H3_EVT_L2_REJOIN = 6U                                                      /* L2 未登记要求重入网 */
} h3_evt_kind_t;

typedef struct
{
    h3_evt_kind_t kind;                                                        /* 事件类型 */
    bool accepted;                                                             /* 入网是否接受 */
    bool same_seq;                                                             /* L2 是否匹配上帧 seq12 */
    uint8_t slot_id;                                                           /* 槽位号（0..8） */
    uint8_t sf_nom;                                                            /* 分配标称超帧 */
    uint8_t local_ch;                                                          /* 区内信道号 */
    uint16_t sensor_id;                                                        /* 传感器编号 */
    uint16_t seq12;                                                            /* 帧序号 */
    int16_t temp_centi_c;                                                      /* 温度（0.01 C） */
    int16_t phase_err_ticks;                                                   /* 测得相位误差（ticks） */
    int8_t rssi_dbm;                                                           /* 接收 RSSI（dBm） */
    uint32_t slot_l1_cnt;                                                      /* 槽位累计 L1 帧数 */
} h3_log_evt_t;

/* 全部槽位表、收发缓冲、延迟日志事件均静态分配，零动态堆占用。 */
static h3_slot_t s_slots[PROTO_MAX_SENSORS_PER_AREA];
static uint8_t s_tx_buf[RF_LINK_MAX_PAYLOAD];
static uint8_t s_rx_buf[RF_LINK_MAX_PAYLOAD];
static h3_log_evt_t s_l1_evts[H3_MAX_RX_PER_WINDOW];
static h3_log_evt_t s_l2_evts[H3_MAX_RX_PER_WINDOW];
static uint8_t s_l1_evt_count;
static uint8_t s_l2_evt_count;
static uint32_t s_total_join;
static uint32_t s_total_l1;
static uint32_t s_total_l2;
static uint32_t s_total_drop;

#if (CTM_ENABLE_UART_LOG != 0)
static UART_Handle s_uart_handle;
static char s_uart_buf[H3_UART_BUF_SIZE];

static void h3_log_open(void)
{
    UART_Params params;

    UART_init();
    UART_Params_init(&params);
    params.writeDataMode = UART_DATA_BINARY;
    params.baudRate = 115200;
    s_uart_handle = UART_open(Board_UART0, &params);
}

static void h3_log_flush(int length)
{
    if ((s_uart_handle != NULL) && (length > 0) &&
        ((size_t)length < sizeof(s_uart_buf)))
    {
        (void)UART_write(s_uart_handle, s_uart_buf, (size_t)length);
    }
}

static void h3_log_boot(uint8_t local_ch)
{
    h3_log_flush(snprintf(
        s_uart_buf,
        sizeof(s_uart_buf),
        "[H3_RLY] BOOT area=%u ch=%u drop_l1_n=%u\r\n",
        (unsigned int)CTM_H3_RELAY_AREA_ID,
        (unsigned int)local_ch,
        (unsigned int)CTM_H3_RELAY_DROP_L1_EVERY_N));
}

static void h3_log_event(uint32_t sf_idx, const h3_log_evt_t *evt)
{
    if (evt == NULL)
    {
        return;
    }

    switch (evt->kind)
    {
        case H3_EVT_L1_RX:
            h3_log_flush(snprintf(
                s_uart_buf,
                sizeof(s_uart_buf),
                "[H3_RLY] L1_RX sf=%lu slot=%u id=0x%04X seq=%u "
                "temp=%d err=%d rssi=%d\r\n",
                (unsigned long)sf_idx,
                (unsigned int)evt->slot_id,
                (unsigned int)evt->sensor_id,
                (unsigned int)evt->seq12,
                (int)evt->temp_centi_c,
                (int)evt->phase_err_ticks,
                (int)evt->rssi_dbm));
            break;

        case H3_EVT_L1_DROP:
            h3_log_flush(snprintf(
                s_uart_buf,
                sizeof(s_uart_buf),
                "[H3_RLY] L1_DROP_TEST sf=%lu slot=%u id=0x%04X seq=%u "
                "cnt=%lu err=%d rssi=%d\r\n",
                (unsigned long)sf_idx,
                (unsigned int)evt->slot_id,
                (unsigned int)evt->sensor_id,
                (unsigned int)evt->seq12,
                (unsigned long)evt->slot_l1_cnt,
                (int)evt->phase_err_ticks,
                (int)evt->rssi_dbm));
            break;

        case H3_EVT_L1_REJOIN:
            h3_log_flush(snprintf(
                s_uart_buf,
                sizeof(s_uart_buf),
                "[H3_RLY] L1_REJOIN sf=%lu slot=%u id=0x%04X seq=%u "
                "err=%d rssi=%d\r\n",
                (unsigned long)sf_idx,
                (unsigned int)evt->slot_id,
                (unsigned int)evt->sensor_id,
                (unsigned int)evt->seq12,
                (int)evt->phase_err_ticks,
                (int)evt->rssi_dbm));
            break;

        case H3_EVT_JOIN:
            h3_log_flush(snprintf(
                s_uart_buf,
                sizeof(s_uart_buf),
                "[H3_RLY] JOIN sf=%lu area=%u id=0x%04X slot=%u ch=%u "
                "sf_nom=%u acc=%u err=%d rssi=%d\r\n",
                (unsigned long)sf_idx,
                (unsigned int)CTM_H3_RELAY_AREA_ID,
                (unsigned int)evt->sensor_id,
                (unsigned int)evt->slot_id,
                (unsigned int)evt->local_ch,
                (unsigned int)evt->sf_nom,
                evt->accepted ? 1U : 0U,
                (int)evt->phase_err_ticks,
                (int)evt->rssi_dbm));
            break;

        case H3_EVT_L2_RX:
            h3_log_flush(snprintf(
                s_uart_buf,
                sizeof(s_uart_buf),
                "[H3_RLY] L2_RX sf=%lu slot=%u id=0x%04X seq=%u "
                "temp=%d same_seq=%u err=%d rssi=%d\r\n",
                (unsigned long)sf_idx,
                (unsigned int)evt->slot_id,
                (unsigned int)evt->sensor_id,
                (unsigned int)evt->seq12,
                (int)evt->temp_centi_c,
                evt->same_seq ? 1U : 0U,
                (int)evt->phase_err_ticks,
                (int)evt->rssi_dbm));
            break;

        case H3_EVT_L2_REJOIN:
            h3_log_flush(snprintf(
                s_uart_buf,
                sizeof(s_uart_buf),
                "[H3_RLY] L2_REJOIN sf=%lu slot=%u id=0x%04X seq=%u "
                "err=%d rssi=%d\r\n",
                (unsigned long)sf_idx,
                (unsigned int)evt->slot_id,
                (unsigned int)evt->sensor_id,
                (unsigned int)evt->seq12,
                (int)evt->phase_err_ticks,
                (int)evt->rssi_dbm));
            break;

        default:
            break;
    }
}

static void h3_log_hb(uint32_t sf_idx, uint8_t local_ch, uint16_t mask)
{
    h3_log_flush(snprintf(
        s_uart_buf,
        sizeof(s_uart_buf),
        "[H3_RLY] HB sf=%lu ch=%u area=%u mask=0x%03X "
        "join=%lu l1=%lu l2=%lu drop=%lu\r\n",
        (unsigned long)sf_idx,
        (unsigned int)local_ch,
        (unsigned int)CTM_H3_RELAY_AREA_ID,
        (unsigned int)mask,
        (unsigned long)s_total_join,
        (unsigned long)s_total_l1,
        (unsigned long)s_total_l2,
        (unsigned long)s_total_drop));
}

static void h3_log_error(const char *msg)
{
    if ((s_uart_handle != NULL) && (msg != NULL))
    {
        (void)UART_write(s_uart_handle, msg, strlen(msg));
    }
}
#else
static void h3_log_open(void)
{
}

static void h3_log_boot(uint8_t local_ch)
{
    (void)local_ch;
}

static void h3_log_event(uint32_t sf_idx, const h3_log_evt_t *evt)
{
    (void)sf_idx;
    (void)evt;
}

static void h3_log_hb(uint32_t sf_idx, uint8_t local_ch, uint16_t mask)
{
    (void)sf_idx;
    (void)local_ch;
    (void)mask;
}

static void h3_log_error(const char *msg)
{
    (void)msg;
}
#endif

static void h3_sleep_ms(uint32_t sleep_ms)
{
    uint32_t tick_us = Clock_tickPeriod;
    uint32_t rtos_ticks;

    if (tick_us == 0U)
    {
        tick_us = 10U;
    }
    if (sleep_ms > H3_SLEEP_MAX_MS)
    {
        sleep_ms = H3_SLEEP_MAX_MS;
    }
    rtos_ticks = (sleep_ms * 1000U) / tick_us;
    if (rtos_ticks == 0U)
    {
        rtos_ticks = 1U;
    }
    Task_sleep(rtos_ticks);
}

/*
 * 台架中继精确定时等待（市电供电，不调用 rf_link_yield()）。
 * 距目标 >6 ms 走粗休眠，1~6 ms 走细休眠，末段有界自旋对齐 RAT 节拍。
 */
static void h3_wait_until_rat(uint32_t target_rat)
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
        now = rf_link_get_rat_time();
        rem = TIME_DIFF(target_rat, now);
        if (rem <= H3_SLEEP_COARSE_GUARD_TICKS)
        {
            break;
        }
        sleep_ms = ((uint32_t)rem - H3_SLEEP_COARSE_MARGIN_TICKS) /
                   RF_LINK_RAT_TICKS_PER_MS;
        if (sleep_ms > H3_SLEEP_MAX_MS)
        {
            sleep_ms = H3_SLEEP_MAX_MS;
        }
        rtos_ticks = (sleep_ms * 1000U) / tick_us;
        if (rtos_ticks == 0U)
        {
            rtos_ticks = 1U;
        }
        Task_sleep(rtos_ticks);
    }

    rem = TIME_DIFF(target_rat, rf_link_get_rat_time());
    if (rem > H3_SLEEP_FINE_GUARD_TICKS)
    {
        fine_us = ((uint32_t)rem - H3_SLEEP_FINE_MARGIN_TICKS) / 4U;
        rtos_ticks = fine_us / tick_us;
        if (rtos_ticks > 0U)
        {
            Task_sleep(rtos_ticks);
        }
    }

    for (spin = 0U; spin < H3_FINAL_ALIGN_MAX_SPINS; spin++)
    {
        now = rf_link_get_rat_time();
        rem = TIME_DIFF(target_rat, now);
        if ((rem <= 0) || (rem > H3_SLEEP_COARSE_GUARD_TICKS))
        {
            break;
        }
    }
}

static uint16_t h3_current_occupied_mask(void)
{
    uint16_t mask = 0U;
    uint8_t idx;

    for (idx = 0U; idx < PROTO_MAX_SENSORS_PER_AREA; idx++)
    {
        if (s_slots[idx].occupied)
        {
            mask |= (uint16_t)(1U << idx);
        }
    }
    return mask;
}

static void h3_send_s_ack(uint8_t slot_id,
                          uint16_t seq12,
                          uint8_t assigned_subslot,
                          int16_t phase_err_ticks,
                          bool rejoin_req)
{
    proto_s_ack_t ack;
    size_t tx_len;

    ack.slot_id = slot_id;
    ack.rejoin_req = rejoin_req;
    ack.echo_seq_low = (uint8_t)(seq12 & 0xFFU);
    ack.assigned_subslot = assigned_subslot;
    ack.phase_err_ticks = phase_err_ticks;

    tx_len = proto_encode_s_ack(&ack, s_tx_buf, sizeof(s_tx_buf));
    if (tx_len > 0U)
    {
        (void)rf_link_send(s_tx_buf, (uint8_t)tx_len);
    }
}

static uint8_t h3_find_or_alloc_slot(uint16_t sensor_id)
{
    uint8_t idx;

    for (idx = 0U; idx < PROTO_MAX_SENSORS_PER_AREA; idx++)
    {
        if (s_slots[idx].occupied && (s_slots[idx].sensor_id == sensor_id))
        {
            return idx;
        }
    }
    for (idx = 0U; idx < PROTO_MAX_SENSORS_PER_AREA; idx++)
    {
        if (!s_slots[idx].occupied)
        {
            return idx;
        }
    }
    return PROTO_MAX_SENSORS_PER_AREA;
}

static void h3_record_l1_evt(const h3_log_evt_t *evt)
{
    if (s_l1_evt_count < H3_MAX_RX_PER_WINDOW)
    {
        s_l1_evts[s_l1_evt_count] = *evt;
        s_l1_evt_count++;
    }
}

static void h3_record_l2_evt(const h3_log_evt_t *evt)
{
    if (s_l2_evt_count < H3_MAX_RX_PER_WINDOW)
    {
        s_l2_evts[s_l2_evt_count] = *evt;
        s_l2_evt_count++;
    }
}

static void h3_run_l0_beacon(uint32_t sf_start, uint32_t sf_idx)
{
    proto_area_bcn_t bcn;
    uint16_t occupied_mask;
    size_t tx_len;

    h3_wait_until_rat(sf_start);
    occupied_mask = h3_current_occupied_mask();

    bcn.join_permit = (occupied_mask != PROTO_OCCUPIED_MASK_ALL);
    bcn.area_id = CTM_H3_RELAY_AREA_ID;
    bcn.sf_idx_epoch = (uint16_t)(sf_idx & 0xFFFFU);
    bcn.occupied_mask = occupied_mask;
    bcn.sched_ver = H3_SCHED_VER;
    bcn.free_l2_offset = H3_FREE_L2_OFFSET;
    bcn.rtc_stamp = (uint16_t)((sf_start >> 12) & 0xFFFFU);

    tx_len = proto_encode_area_bcn(&bcn, s_tx_buf, sizeof(s_tx_buf));
    if (tx_len > 0U)
    {
        (void)rf_link_send_long_preamble(s_tx_buf,
                                         (uint8_t)tx_len,
                                         RF_LINK_LONG_PREAMBLE_MS);
    }
}

static void h3_run_l1_window(uint32_t sf_start)
{
    uint32_t l1_start = sf_start + H3_L1_WIN_START_TICKS;
    uint32_t l1_end = sf_start + H3_L1_WIN_END_TICKS;
    uint32_t expected_sfd = sf_start + SENSOR_L1_TX_OFFSET_TICKS;
    uint8_t pkt;

    h3_wait_until_rat(l1_start);
    for (pkt = 0U; pkt < H3_MAX_RX_PER_WINDOW; pkt++)
    {
        int32_t rem = TIME_DIFF(l1_end, rf_link_get_rat_time());
        uint32_t timeout_ms;
        int8_t rssi = 0;
        uint32_t rx_sfd = 0U;
        int rx_len;
        proto_s_data_t s_data;
        int16_t phase_err;
        h3_slot_t *slot;
        h3_log_evt_t evt;
        bool drop_ack;

        if (rem <= (int32_t)RF_LINK_RAT_TICKS_PER_MS)
        {
            break;
        }
        timeout_ms = (uint32_t)rem / RF_LINK_RAT_TICKS_PER_MS;
        rx_len = rf_link_recv_ts(s_rx_buf,
                                 (uint8_t)sizeof(s_rx_buf),
                                 timeout_ms,
                                 &rssi,
                                 &rx_sfd);
        if (rx_len <= 0)
        {
            break;
        }

        if (!proto_decode_s_data(s_rx_buf, (size_t)rx_len, &s_data))
        {
            continue;
        }
        if ((s_data.record.area_id != CTM_H3_RELAY_AREA_ID) ||
            (s_data.slot_id >= PROTO_MAX_SENSORS_PER_AREA))
        {
            continue;
        }

        phase_err = proto_clamp_phase_err_ticks(TIME_DIFF(rx_sfd,
                                                          expected_sfd));
        slot = &s_slots[s_data.slot_id];
        memset(&evt, 0, sizeof(evt));
        evt.slot_id = s_data.slot_id;
        evt.sensor_id = s_data.record.sensor_id;
        evt.seq12 = s_data.record.seq12;
        evt.temp_centi_c = s_data.record.temp_centi_c;
        evt.phase_err_ticks = phase_err;
        evt.rssi_dbm = rssi;

        if ((!slot->occupied) || (slot->sensor_id != s_data.record.sensor_id))
        {
            h3_send_s_ack(s_data.slot_id,
                          s_data.record.seq12,
                          proto_local_sf_nom(CTM_H3_RELAY_AREA_ID,
                                             s_data.slot_id),
                          phase_err,
                          true);
            evt.kind = H3_EVT_L1_REJOIN;
            h3_record_l1_evt(&evt);
            continue;
        }

        slot->l1_rx_count++;
        s_total_l1++;
        slot->last_seq12 = s_data.record.seq12;
        slot->last_temp_centi_c = s_data.record.temp_centi_c;
        slot->has_last_seq = true;
        evt.slot_l1_cnt = slot->l1_rx_count;

#if (CTM_H3_RELAY_DROP_L1_EVERY_N > 0U)
        drop_ack = ((slot->l1_rx_count % CTM_H3_RELAY_DROP_L1_EVERY_N) == 0U);
#else
        drop_ack = false;
#endif
        if (!drop_ack)
        {
            h3_send_s_ack(s_data.slot_id,
                          s_data.record.seq12,
                          slot->sf_nom,
                          phase_err,
                          false);
            evt.kind = H3_EVT_L1_RX;
        }
        else
        {
            slot->dropped_l1_ack++;
            s_total_drop++;
            evt.kind = H3_EVT_L1_DROP;
        }
        h3_record_l1_evt(&evt);
    }
}

static void h3_handle_l2_join(uint32_t expected_sfd,
                              uint32_t rx_sfd,
                              int8_t rssi,
                              uint8_t local_ch,
                              int rx_len)
{
    proto_join_req_t req;
    proto_join_rsp_t rsp;
    h3_log_evt_t evt;
    uint8_t slot_id;
    int16_t phase_err;
    size_t tx_len;

    if (!proto_decode_join_req(s_rx_buf, (size_t)rx_len, &req))
    {
        return;
    }
    if (req.target_area_id != CTM_H3_RELAY_AREA_ID)
    {
        return;
    }

    phase_err = proto_clamp_phase_err_ticks(TIME_DIFF(rx_sfd, expected_sfd));
    slot_id = h3_find_or_alloc_slot(req.sensor_id);

    memset(&rsp, 0, sizeof(rsp));
    rsp.area_id = CTM_H3_RELAY_AREA_ID;
    rsp.sensor_id = req.sensor_id;
    rsp.local_ch = local_ch;
    rsp.phase_err_ticks = phase_err;

    if (slot_id < PROTO_MAX_SENSORS_PER_AREA)
    {
        h3_slot_t *slot = &s_slots[slot_id];

        if ((!slot->occupied) || (slot->sensor_id != req.sensor_id))
        {
            memset(slot, 0, sizeof(*slot));
            slot->occupied = true;
            slot->sensor_id = req.sensor_id;
            slot->sf_nom = proto_local_sf_nom(CTM_H3_RELAY_AREA_ID, slot_id);
        }
        else
        {
            slot->has_last_seq = false;
        }

        rsp.accepted = true;
        rsp.slot_id = slot_id;
        rsp.sf_nom = slot->sf_nom;
        s_total_join++;
    }
    else
    {
        rsp.accepted = false;
        rsp.slot_id = 0U;
        rsp.sf_nom = 0U;
    }

    tx_len = proto_encode_join_rsp(&rsp, s_tx_buf, sizeof(s_tx_buf));
    if (tx_len > 0U)
    {
        (void)rf_link_send(s_tx_buf, (uint8_t)tx_len);
    }

    memset(&evt, 0, sizeof(evt));
    evt.kind = H3_EVT_JOIN;
    evt.accepted = rsp.accepted;
    evt.slot_id = rsp.slot_id;
    evt.sf_nom = rsp.sf_nom;
    evt.local_ch = rsp.local_ch;
    evt.sensor_id = req.sensor_id;
    evt.phase_err_ticks = phase_err;
    evt.rssi_dbm = rssi;
    h3_record_l2_evt(&evt);
}

static void h3_handle_l2_data(uint32_t expected_sfd,
                              uint32_t rx_sfd,
                              int8_t rssi,
                              int rx_len)
{
    proto_s_data_t s_data;
    h3_slot_t *slot;
    h3_log_evt_t evt;
    int16_t phase_err;
    bool same_seq;

    if (!proto_decode_s_data(s_rx_buf, (size_t)rx_len, &s_data))
    {
        return;
    }
    if ((s_data.record.area_id != CTM_H3_RELAY_AREA_ID) ||
        (s_data.slot_id >= PROTO_MAX_SENSORS_PER_AREA))
    {
        return;
    }

    phase_err = proto_clamp_phase_err_ticks(TIME_DIFF(rx_sfd, expected_sfd));
    slot = &s_slots[s_data.slot_id];

    memset(&evt, 0, sizeof(evt));
    evt.slot_id = s_data.slot_id;
    evt.sensor_id = s_data.record.sensor_id;
    evt.seq12 = s_data.record.seq12;
    evt.temp_centi_c = s_data.record.temp_centi_c;
    evt.phase_err_ticks = phase_err;
    evt.rssi_dbm = rssi;

    if (slot->occupied && (slot->sensor_id == s_data.record.sensor_id))
    {
        slot->l2_rx_count++;
        s_total_l2++;
        same_seq = slot->has_last_seq &&
                   (slot->last_seq12 == s_data.record.seq12);
        slot->last_seq12 = s_data.record.seq12;
        slot->last_temp_centi_c = s_data.record.temp_centi_c;
        slot->has_last_seq = true;

        h3_send_s_ack(s_data.slot_id,
                      s_data.record.seq12,
                      slot->sf_nom,
                      phase_err,
                      false);
        evt.kind = H3_EVT_L2_RX;
        evt.same_seq = same_seq;
    }
    else
    {
        h3_send_s_ack(s_data.slot_id,
                      s_data.record.seq12,
                      proto_local_sf_nom(CTM_H3_RELAY_AREA_ID, s_data.slot_id),
                      phase_err,
                      true);
        evt.kind = H3_EVT_L2_REJOIN;
    }
    h3_record_l2_evt(&evt);
}

static void h3_run_l2_window(uint32_t sf_start, uint8_t local_ch)
{
    uint32_t l2_start = sf_start + H3_L2_WIN_START_TICKS;
    uint32_t l2_end = sf_start + H3_L2_WIN_END_TICKS;
    uint32_t expected_sfd = sf_start + SENSOR_L2_TX_OFFSET_TICKS;
    uint8_t pkt;

    h3_wait_until_rat(l2_start);
    for (pkt = 0U; pkt < H3_MAX_RX_PER_WINDOW; pkt++)
    {
        int32_t rem = TIME_DIFF(l2_end, rf_link_get_rat_time());
        uint32_t timeout_ms;
        int8_t rssi = 0;
        uint32_t rx_sfd = 0U;
        int rx_len;
        proto_frame_type_t ftype;

        if (rem <= (int32_t)RF_LINK_RAT_TICKS_PER_MS)
        {
            break;
        }
        timeout_ms = (uint32_t)rem / RF_LINK_RAT_TICKS_PER_MS;
        rx_len = rf_link_recv_ts(s_rx_buf,
                                 (uint8_t)sizeof(s_rx_buf),
                                 timeout_ms,
                                 &rssi,
                                 &rx_sfd);
        if (rx_len <= 0)
        {
            break;
        }

        if (!proto_peek_frame_type(s_rx_buf, (size_t)rx_len, &ftype))
        {
            continue;
        }
        if (ftype == PROTO_FRAME_JOIN_REQ)
        {
            h3_handle_l2_join(expected_sfd, rx_sfd, rssi, local_ch, rx_len);
        }
        else if (ftype == PROTO_FRAME_S_DATA)
        {
            h3_handle_l2_data(expected_sfd, rx_sfd, rssi, rx_len);
        }
        else
        {
            continue;
        }
    }
}

static void h3_flush_events(uint32_t sf_idx, uint8_t local_ch)
{
    uint8_t idx;

    for (idx = 0U; idx < s_l1_evt_count; idx++)
    {
        h3_log_event(sf_idx, &s_l1_evts[idx]);
    }
    for (idx = 0U; idx < s_l2_evt_count; idx++)
    {
        h3_log_event(sf_idx, &s_l2_evts[idx]);
    }
    if ((sf_idx % H3_HB_INTERVAL_SF) == 0U)
    {
        h3_log_hb(sf_idx, local_ch, h3_current_occupied_mask());
    }
}

void h3_relay_stub_task_run(void)
{
    uint8_t local_ch = proto_local_channel(CTM_H3_RELAY_AREA_ID);
    uint32_t sf_start;
    uint32_t sf_idx = 0U;

    memset(s_slots, 0, sizeof(s_slots));
    s_total_join = 0U;
    s_total_l1 = 0U;
    s_total_l2 = 0U;
    s_total_drop = 0U;

    h3_log_open();
    if ((!rf_link_init()) || (!rf_link_set_channel(local_ch)))
    {
        h3_log_error("[H3_RLY] INIT_FAIL\r\n");
        for (;;)
        {
            h3_sleep_ms(H3_INIT_RETRY_SLEEP_MS);
        }
    }

    h3_log_boot(local_ch);
    sf_start = rf_link_get_rat_time() + H3_START_DELAY_TICKS;

    for (;;)
    {
        uint32_t now;

        s_l1_evt_count = 0U;
        s_l2_evt_count = 0U;

        h3_run_l0_beacon(sf_start, sf_idx);
        h3_run_l1_window(sf_start);
        h3_run_l2_window(sf_start, local_ch);

        h3_wait_until_rat(sf_start + H3_POST_WLOCAL_TICKS);
        h3_flush_events(sf_idx, local_ch);

        sf_start += SENSOR_SUPERFRAME_TICKS;
        sf_idx++;

        now = rf_link_get_rat_time();
        if (TIME_AFTER_EQ(now, sf_start))
        {
            while (TIME_AFTER_EQ(now, sf_start))
            {
                sf_start += SENSOR_SUPERFRAME_TICKS;
                sf_idx++;
            }
        }
        h3_wait_until_rat(sf_start);
    }
}
