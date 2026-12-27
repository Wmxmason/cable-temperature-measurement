/*
 * V3.0 Phase D Step 14: 12-hop discrete-event chain protocol simulator.
 *
 * End-to-end integration of all 5 pure-C relay modules (IntraArea_Mgr,
 * AggQueue_Arbiter, Sync_RatRtcLoop, Bypass_DedupFSM, Sched_CutoverCtrl)
 * with sensor_fsm and proto_v3 wire-byte codecs. Zero heap allocation.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "agg_queue_arbiter.h"
#include "bypass_dedup_fsm.h"
#include "intra_area_mgr.h"
#include "proto_v3.h"
#include "sched_cutover.h"
#include "sensor_fsm.h"
#include "sync_rat_rtc.h"
#include "time_wrap.h"

#define SIM_HOP_COUNT             12U
#define SIM_SINK_ID               13U
#define SIM_SENSOR_NODES          3U
#define SIM_MAX_DELIV_LEDGER      4096U
#define SIM_MAX_SENT_LEDGER       4096U
#define SIM_LOCAL_TRACK_CAP       1024U
#define SIM_SUBTICK_PER_TICK      1000LL
#define SIM_TICKS_PER_SF          4000000LL
#define SIM_SUBSECINC_DENOM       8388608LL
#define SIM_TICKS_PER_MS          4000U
#define SIM_WIRE_MAX              128U
#define SIM_SRAM_COMBINED_LIMIT   4000UL
#define SIM_PRNG_SEED             0xC0FFEE14U
#define SIM_STRONG_RSSI_THR       ((int8_t)(-90))
#define SIM_WEAK_RSSI_THR         ((int8_t)(-102))

/* Global test failure counter. */
static uint32_t g_failures = 0U;

/* Deterministic xorshift32 PRNG state. */
static uint32_t g_rng_state = SIM_PRNG_SEED;

static void check_cond(bool cond, const char *msg, uint32_t line)
{
    if (!cond)
    {
        printf("FAIL [line %lu]: %s\n",
               (unsigned long)line,
               msg);
        g_failures++;
    }
}

#define CHECK(expr) check_cond((expr), #expr, (uint32_t)__LINE__)

static uint32_t sim_rng_next(void)
{
    uint32_t x = g_rng_state;

    x ^= x << 13U;
    x ^= x >> 17U;
    x ^= x << 5U;
    g_rng_state = x;
    return x;
}

typedef struct
{
    uint16_t area_id;
    uint16_t sensor_id;
    uint16_t seq12;
    uint32_t origin_sf;
    uint32_t deliver_sf;
    bool valid;
} sim_ledger_entry_t;

typedef struct
{
    uint16_t area_id;
    uint16_t sensor_id;
    uint16_t seq12;
    uint32_t origin_sf;
    uint32_t exit_sf;
    bool exited;
    bool valid;
} sim_local_track_t;

typedef struct
{
    uint16_t area_id;
    uint8_t hop_index;
    intra_area_mgr_t intra;
    agg_queue_arbiter_t agg;
    sync_rat_rtc_t sync;
    bypass_dedup_fsm_t bypass;
    sched_cutover_ctrl_t sched;
    int64_t phase_subticks;
    int32_t true_ppm;
    uint8_t probe_seq;
    uint16_t next_seq[PROTO_MAX_SENSORS_PER_AREA];
    bool power_off;
    bool rx_dead_half;
    bool bypass_50k_fade;
    int8_t link_probe_fwd_rssi;
    int8_t link_probe_rev_rssi;
    bool first_slow_done;
    int64_t first_slow_resid_num;
    bool s1_entered_this_sf;
    uint8_t s1_trigger_slot;
    uint32_t s1_trigger_sf;
    uint8_t s1_switch_slot_delay;
    bool s1_switch_measured;
    uint32_t sync_lost_in_steady;
} sim_relay_t;

typedef struct
{
    uint16_t area_id;
    uint8_t sched_ver;
    sync_rat_rtc_t sync;
    bypass_dedup_fsm_t dedup;
    agg_queue_arbiter_t agg;
    bool throttle_enabled;
    uint8_t throttle_budget_per_sf;
    uint8_t throttle_period_sf;
    uint8_t throttle_cap;
    uint32_t delivered_count;
    uint32_t dup_delivered_count;
    uint32_t max_e2e_sf;
    uint32_t sent_count;
    sim_ledger_entry_t sent[SIM_MAX_SENT_LEDGER];
    uint32_t sent_used;
    sim_ledger_entry_t deliv[SIM_MAX_DELIV_LEDGER];
    uint32_t deliv_used;
    uint32_t red_busy_hold_count;
    uint32_t lrm_frames_rx;
    uint32_t lrm_max_wire_len;
    uint32_t lrm_batch_seqs[16];
    uint8_t lrm_rec_counts[16];
    uint32_t lrm_seq_count;
    uint32_t dual_version_tx_count;
    uint32_t cochannel_collision_count;
    uint32_t wbyp_lbt_escalations;
    bool lbt_slot_armed;
    uint32_t lbt_slot_sf;
    uint8_t lbt_slot_p;
    bool lbt_skipped_tx_ok;
    bool saw_switchback_pending;
} sim_sink_t;

typedef struct
{
    uint16_t target_area_id;
    uint16_t sensor_id;
    sensor_fsm_t fsm;
    uint32_t rat_tick;
    uint32_t reports_sent;
    uint32_t reports_acked;
    bool joined;
} sim_real_sensor_t;

typedef struct
{
    sim_relay_t relays[SIM_HOP_COUNT];
    sim_sink_t sink;
    sim_local_track_t local_track[SIM_LOCAL_TRACK_CAP];
    uint32_t local_track_used;
    uint32_t local_max_exit_sec_r11;
    uint32_t local_max_exit_sec_r12;
    uint16_t local_slot_mask_r11;
    uint16_t local_slot_mask_r12;
    bool saw_tier_low;
    bool saw_tier_med;
    bool saw_tier_high;
    bool tier_high_pure_local;
    bool tier_audit_active;
    bool r12_refill_at_60s;
    uint32_t r12_reinjected_cnt;
    uint32_t current_sf;
    bool steady_audit_sync;
    bool track_local_r11_r12;
    uint16_t bypass_origin_area_min;
    uint16_t bypass_origin_area_max;
    uint32_t bypass_delivered;
    uint32_t bypass_sent;
    bool count_bypass_flow;
    bool lrm_capture_active;
} sim_world_t;

/* Global static simulation world (zero heap allocation). */
static sim_world_t g_world;

static int64_t sim_abs_i64(int64_t v)
{
    return (v < 0) ? -v : v;
}

static int16_t sim_measure_phase_err_ticks(const sim_relay_t *child,
                                           int64_t parent_phase_subticks)
{
    int64_t diff_sub = child->phase_subticks - parent_phase_subticks;
    int64_t ticks = diff_sub / SIM_SUBTICK_PER_TICK;

    if (ticks > 32767LL)
    {
        return 32767;
    }
    if (ticks < -32768LL)
    {
        return -32768;
    }
    return (int16_t)ticks;
}

static void sim_apply_phase_corr(sim_relay_t *r, int32_t corr_ticks)
{
    r->phase_subticks -= (int64_t)corr_ticks * SIM_SUBTICK_PER_TICK;
}

static int64_t sim_residual_ppm_num(const sim_relay_t *r)
{
    int32_t offset = sync_loop_subsecinc_offset(&r->sync);

    /* Numerator of effective ppm * SIM_SUBSECINC_DENOM. */
    return ((int64_t)r->true_ppm * SIM_SUBSECINC_DENOM) +
           ((int64_t)offset * 1000000LL);
}

static void sim_ledger_record_sent(sim_sink_t *sink,
                                   uint16_t area_id,
                                   uint16_t sensor_id,
                                   uint16_t seq12,
                                   uint32_t origin_sf)
{
    uint32_t idx;

    sink->sent_count++;
    if (sink->sent_used < SIM_MAX_SENT_LEDGER)
    {
        idx = sink->sent_used++;
        sink->sent[idx].area_id = area_id;
        sink->sent[idx].sensor_id = sensor_id;
        sink->sent[idx].seq12 = seq12;
        sink->sent[idx].origin_sf = origin_sf;
        sink->sent[idx].deliver_sf = 0U;
        sink->sent[idx].valid = true;
    }
}

static int32_t sim_find_sent(const sim_sink_t *sink,
                             uint16_t area_id,
                             uint16_t sensor_id,
                             uint16_t seq12)
{
    uint32_t i;

    for (i = 0U; i < sink->sent_used; i++)
    {
        if (sink->sent[i].valid &&
            sink->sent[i].area_id == area_id &&
            sink->sent[i].sensor_id == sensor_id &&
            sink->sent[i].seq12 == seq12)
        {
            return (int32_t)i;
        }
    }
    return -1;
}

static void sim_ledger_record_delivered(sim_world_t *w,
                                        const proto_record_t *rec,
                                        uint32_t deliver_sf)
{
    sim_sink_t *sink = &w->sink;
    uint32_t i;
    int32_t sidx;
    uint32_t e2e_sf;

    for (i = 0U; i < sink->deliv_used; i++)
    {
        if (sink->deliv[i].valid &&
            sink->deliv[i].area_id == rec->area_id &&
            sink->deliv[i].sensor_id == rec->sensor_id &&
            sink->deliv[i].seq12 == rec->seq12)
        {
            sink->dup_delivered_count++;
            return;
        }
    }

    sink->delivered_count++;
    sidx = sim_find_sent(sink, rec->area_id, rec->sensor_id, rec->seq12);
    if (sidx >= 0)
    {
        e2e_sf = deliver_sf - sink->sent[(uint32_t)sidx].origin_sf;
        sink->sent[(uint32_t)sidx].deliver_sf = deliver_sf;
        if (e2e_sf > sink->max_e2e_sf)
        {
            sink->max_e2e_sf = e2e_sf;
        }
    }

    if (sink->deliv_used < SIM_MAX_DELIV_LEDGER)
    {
        i = sink->deliv_used++;
        sink->deliv[i].area_id = rec->area_id;
        sink->deliv[i].sensor_id = rec->sensor_id;
        sink->deliv[i].seq12 = rec->seq12;
        sink->deliv[i].origin_sf = (sidx >= 0) ?
                                   sink->sent[(uint32_t)sidx].origin_sf :
                                   deliver_sf;
        sink->deliv[i].deliver_sf = deliver_sf;
        sink->deliv[i].valid = true;
    }

    if (w->count_bypass_flow &&
        rec->area_id >= w->bypass_origin_area_min &&
        rec->area_id <= w->bypass_origin_area_max)
    {
        w->bypass_delivered++;
    }
}

static void sim_local_track_add(sim_world_t *w,
                                uint16_t area_id,
                                uint16_t sensor_id,
                                uint8_t slot_id,
                                uint16_t seq12,
                                uint32_t origin_sf)
{
    uint32_t idx;

    if (!w->track_local_r11_r12 || (area_id != 11U && area_id != 12U))
    {
        return;
    }
    if (slot_id < PROTO_MAX_SENSORS_PER_AREA)
    {
        if (area_id == 11U)
        {
            w->local_slot_mask_r11 |= (uint16_t)(1U << slot_id);
        }
        else
        {
            w->local_slot_mask_r12 |= (uint16_t)(1U << slot_id);
        }
    }
    if (w->local_track_used < SIM_LOCAL_TRACK_CAP)
    {
        idx = w->local_track_used++;
        w->local_track[idx].area_id = area_id;
        w->local_track[idx].sensor_id = sensor_id;
        w->local_track[idx].seq12 = seq12;
        w->local_track[idx].origin_sf = origin_sf;
        w->local_track[idx].exit_sf = 0U;
        w->local_track[idx].exited = false;
        w->local_track[idx].valid = true;
    }
}

static void sim_local_track_mark_exited(sim_world_t *w,
                                        uint16_t area_id,
                                        const proto_agg_data_t *frame,
                                        uint32_t exit_sf)
{
    uint8_t k;
    uint32_t i;
    uint32_t elapsed;

    if (!w->track_local_r11_r12 || (area_id != 11U && area_id != 12U))
    {
        return;
    }
    for (k = 0U; k < frame->record_count; k++)
    {
        if (frame->records[k].area_id != area_id)
        {
            continue;
        }
        for (i = 0U; i < w->local_track_used; i++)
        {
            if (w->local_track[i].valid &&
                !w->local_track[i].exited &&
                w->local_track[i].area_id == area_id &&
                w->local_track[i].sensor_id == frame->records[k].sensor_id &&
                w->local_track[i].seq12 == frame->records[k].seq12)
            {
                w->local_track[i].exited = true;
                w->local_track[i].exit_sf = exit_sf;
                elapsed = exit_sf - w->local_track[i].origin_sf;
                if (area_id == 11U && elapsed > w->local_max_exit_sec_r11)
                {
                    w->local_max_exit_sec_r11 = elapsed;
                }
                else if (area_id == 12U && elapsed > w->local_max_exit_sec_r12)
                {
                    w->local_max_exit_sec_r12 = elapsed;
                }
                break;
            }
        }
    }
}

static void sim_audit_arbiter_tier(sim_world_t *w,
                                   const sim_relay_t *tx,
                                   const proto_agg_data_t *frame)
{
    uint8_t max_age;
    uint8_t k;
    uint8_t local_cnt = 0U;
    uint8_t fwd_cnt;

    if (!w->tier_audit_active || (tx->area_id != 12U && tx->area_id != 11U))
    {
        return;
    }
    if (intra_area_mgr_pending_count(&tx->intra) == 0U ||
        agg_arbiter_qfwd_count(&tx->agg) == 0U)
    {
        return;
    }
    max_age = intra_area_mgr_max_wait_age_sec(&tx->intra);
    for (k = 0U; k < frame->record_count; k++)
    {
        if (frame->records[k].area_id == tx->area_id)
        {
            local_cnt++;
        }
    }
    fwd_cnt = (uint8_t)(frame->record_count - local_cnt);
    if (local_cnt == 0U)
    {
        return;
    }
    if (max_age < AGG_LOCAL_AGE_MED_SEC)
    {
        if (fwd_cnt == 6U && local_cnt == 2U)
        {
            w->saw_tier_low = true;
        }
    }
    else if (max_age < AGG_LOCAL_AGE_HIGH_SEC)
    {
        if (fwd_cnt == 4U && local_cnt == 4U)
        {
            w->saw_tier_med = true;
        }
    }
    else
    {
        if (agg_arbiter_qfwd_count(&tx->agg) > 0U &&
            fwd_cnt == 0U &&
            local_cnt == 8U)
        {
            w->saw_tier_high = true;
            w->tier_high_pure_local = true;
        }
    }
}

static bool sim_relay_has_pending_tx(const sim_relay_t *sk)
{
    if (agg_arbiter_backoff_rem_sf(&sk->agg) != 0U)
    {
        return false;
    }
    if (sk->agg.tx_pace_warn && sk->agg.pace_skip_next)
    {
        return false;
    }
    return agg_arbiter_has_inflight(&sk->agg) ||
           (agg_arbiter_qfwd_count(&sk->agg) > 0U) ||
           (intra_area_mgr_pending_count(&sk->intra) > 0U);
}

static void sim_world_init(sim_world_t *w,
                           uint8_t reuse_m,
                           uint8_t sched_ver,
                           uint32_t init_lease_until_sf)
{
    uint8_t i;
    uint16_t area_id;
    uint16_t primary_dst;
    uint16_t bypass_dst;
    bool has_rx;
    bool has_bypass;
    sched_table_t tbl;
    bool ok;

    memset(w, 0, sizeof(*w));
    g_rng_state = SIM_PRNG_SEED;

    w->sink.area_id = SIM_SINK_ID;
    w->sink.sched_ver = sched_ver;
    ok = sync_loop_init(&w->sink.sync, true);
    CHECK(ok);
    ok = bypass_fsm_init(&w->sink.dedup,
                         0U,
                         0U,
                         false,
                         SIM_STRONG_RSSI_THR);
    CHECK(ok);
    ok = agg_arbiter_init(&w->sink.agg, SIM_SINK_ID);
    CHECK(ok);

    for (i = 0U; i < SIM_HOP_COUNT; i++)
    {
        sim_relay_t *r = &w->relays[i];

        area_id = (uint16_t)(i + 1U);
        primary_dst = (uint16_t)(area_id + 1U);
        has_rx = (i > 0U);
        has_bypass = (i + 1U < SIM_HOP_COUNT);
        bypass_dst = has_bypass ? (uint16_t)(area_id + 2U) : 0U;

        r->area_id = area_id;
        r->hop_index = i;
        r->link_probe_fwd_rssi = -78;
        r->link_probe_rev_rssi = -78;

        ok = intra_area_mgr_init(&r->intra, area_id);
        CHECK(ok);
        ok = agg_arbiter_init(&r->agg, area_id);
        CHECK(ok);
        ok = sync_loop_init(&r->sync, false);
        CHECK(ok);
        ok = bypass_fsm_init(&r->bypass,
                             primary_dst,
                             bypass_dst,
                             has_bypass,
                             SIM_STRONG_RSSI_THR);
        CHECK(ok);
        ok = sched_build_node_table(sched_ver,
                                    reuse_m,
                                    i,
                                    has_rx,
                                    primary_dst,
                                    bypass_dst,
                                    has_bypass,
                                    &tbl);
        CHECK(ok);
        ok = sched_ctrl_init(&r->sched,
                             area_id,
                             SIM_WEAK_RSSI_THR,
                             SIM_STRONG_RSSI_THR,
                             &tbl,
                             init_lease_until_sf);
        CHECK(ok);
    }
}

static bool sim_all_relays_locked(const sim_world_t *w)
{
    uint8_t i;

    for (i = 0U; i < SIM_HOP_COUNT; i++)
    {
        if (!sync_loop_is_locked(&w->relays[i].sync))
        {
            return false;
        }
    }
    return true;
}

static bool sim_inject_s_data(sim_world_t *w,
                              uint16_t area_id,
                              uint16_t sensor_id,
                              uint8_t slot_idx,
                              int16_t temp_c,
                              uint16_t hum_pct,
                              bool track_sent)
{
    sim_relay_t *r;
    proto_join_req_t jreq;
    proto_join_rsp_t jrsp;
    proto_s_data_t sdata;
    proto_s_ack_t sack;
    proto_s_ack_t rx_ack;
    uint8_t wire[SIM_WIRE_MAX];
    size_t wlen;
    bool ok;
    uint8_t slot_id;
    uint16_t seq12;

    if (area_id < 1U || area_id > SIM_HOP_COUNT ||
        slot_idx >= PROTO_MAX_SENSORS_PER_AREA)
    {
        return false;
    }
    r = &w->relays[area_id - 1U];
    if (r->power_off)
    {
        return false;
    }

    slot_id = intra_area_mgr_find_slot(&r->intra, sensor_id);
    if (slot_id == INTRA_AREA_INVALID_SLOT)
    {
        proto_join_req_t rx_jreq;
        proto_join_rsp_t rx_jrsp;

        jreq.is_rejoin = false;
        jreq.target_area_id = area_id;
        jreq.sensor_id = sensor_id;
        wlen = proto_encode_join_req(&jreq, wire, sizeof(wire));
        CHECK(wlen == PROTO_JOIN_REQ_LEN);
        ok = proto_decode_join_req(wire, wlen, &rx_jreq);
        CHECK(ok);
        ok = intra_area_mgr_on_join_req(&r->intra, &rx_jreq, 0, &jrsp);
        CHECK(ok && jrsp.accepted);
        wlen = proto_encode_join_rsp(&jrsp, wire, sizeof(wire));
        CHECK(wlen == PROTO_JOIN_RSP_LEN);
        ok = proto_decode_join_rsp(wire, wlen, &rx_jrsp);
        CHECK(ok && rx_jrsp.accepted);
        slot_id = rx_jrsp.slot_id;
    }

    seq12 = r->next_seq[slot_idx];
    r->next_seq[slot_idx] = (uint16_t)((seq12 + 1U) & PROTO_SEQ12_MASK);

    sdata.slot_id = slot_id;
    sdata.is_l2_retry = false;
    sdata.record.area_id = area_id;
    sdata.record.sensor_id = sensor_id;
    sdata.record.temp_centi_c = temp_c;
    sdata.record.hum_centi_pct = hum_pct;
    sdata.record.seq12 = seq12;
    sdata.record.age4 = 0U;

    wlen = proto_encode_s_data(&sdata, wire, sizeof(wire));
    CHECK(wlen == PROTO_S_DATA_LEN);
    ok = intra_area_mgr_on_s_data_raw(&r->intra, wire, wlen, 0, &sack);
    CHECK(ok && !sack.rejoin_req);
    wlen = proto_encode_s_ack(&sack, wire, sizeof(wire));
    CHECK(wlen == PROTO_S_ACK_LEN);
    ok = proto_decode_s_ack(wire, wlen, &rx_ack);
    CHECK(ok);

    if (track_sent)
    {
        sim_ledger_record_sent(&w->sink,
                               area_id,
                               sensor_id,
                               seq12,
                               w->current_sf);
        sim_local_track_add(w,
                            area_id,
                            sensor_id,
                            slot_id,
                            seq12,
                            w->current_sf);
        if (w->count_bypass_flow &&
            area_id >= w->bypass_origin_area_min &&
            area_id <= w->bypass_origin_area_max)
        {
            w->bypass_sent++;
        }
    }
    return true;
}

static void sim_step_phase0(sim_world_t *w, uint32_t sf)
{
    uint8_t i;
    int64_t drift_sub;
    int32_t offset;
    bool cutover_fired;

    w->current_sf = sf;
    for (i = 0U; i < SIM_HOP_COUNT; i++)
    {
        sim_relay_t *r = &w->relays[i];
        bool prev_locked;
        bool timed_out;

        r->s1_entered_this_sf = false;
        if (r->power_off)
        {
            continue;
        }

        offset = sync_loop_subsecinc_offset(&r->sync);
        drift_sub = -(((int64_t)r->true_ppm * 4000LL) +
                      (((int64_t)offset * 4000000000LL) /
                       SIM_SUBSECINC_DENOM));
        r->phase_subticks += drift_sub;

        cutover_fired = sched_ctrl_step_sf(&r->sched, sf);
        if (cutover_fired)
        {
            bypass_fsm_set_targets(&r->bypass,
                                   r->sched.active.primary_dst,
                                   r->sched.active.bypass_dst,
                                   r->sched.active.has_bypass_target);
        }

        (void)intra_area_mgr_tick(&r->intra, 1U);
        (void)agg_arbiter_tick(&r->agg, 1U);
        prev_locked = sync_loop_is_locked(&r->sync);
        timed_out = sync_loop_tick(&r->sync, 1U);
        if (w->steady_audit_sync && prev_locked && timed_out)
        {
            r->sync_lost_in_steady++;
        }
        bypass_fsm_tick(&r->bypass, 1U);
        (void)bypass_fsm_try_switchback(&r->bypass,
                                        agg_arbiter_has_inflight(&r->agg));
        sched_ctrl_neighbor_tick(&r->sched, 1U);
    }
}

static bool sim_is_relay_tx_active_at(const sim_world_t *w,
                                      uint8_t idx,
                                      uint32_t sf,
                                      uint8_t p_slot,
                                      uint8_t *out_ver,
                                      uint8_t *out_ch,
                                      bool *out_is_s1)
{
    const sim_relay_t *r = &w->relays[idx];
    uint8_t ver = 0U;
    uint8_t ch = SCHED_INVALID_CHANNEL;
    bool s1_active;
    sched_slot_role_t role;

    if (r->power_off)
    {
        return false;
    }
    if (!sync_loop_tx_allowed(&r->sync))
    {
        return false;
    }
    if (!sched_ctrl_tx_permitted(&r->sched, sf, &ver))
    {
        return false;
    }
    s1_active = (bypass_fsm_tx_state(&r->bypass) == BYPASS_TX_S1_50K);
    role = sched_query_slot_role(&r->sched.active, sf, p_slot, s1_active, &ch);
    if (role == SCHED_ROLE_TX_PRIMARY || role == SCHED_ROLE_TX_BYPASS_S1)
    {
        if (out_ver != NULL)
        {
            *out_ver = ver;
        }
        if (out_ch != NULL)
        {
            *out_ch = ch;
        }
        if (out_is_s1 != NULL)
        {
            *out_is_s1 = (role == SCHED_ROLE_TX_BYPASS_S1);
        }
        return true;
    }
    return false;
}

static bool sim_deliver_agg_wire(sim_world_t *w,
                                 sim_relay_t *tx,
                                 uint16_t dst_id,
                                 bool is_bypass,
                                 bool is_lrm,
                                 uint8_t sched_ver,
                                 uint8_t p_slot,
                                 uint32_t sf,
                                 bool *out_was_lbt_busy)
{
    proto_agg_data_t frame;
    proto_agg_data_t rx_frame;
    proto_record_t new_recs[PROTO_AGG_MAX_RECORDS_50K];
    proto_chain_ack_t ack;
    proto_chain_ack_t rx_ack;
    uint8_t wire[SIM_WIRE_MAX];
    size_t wlen;
    uint8_t new_cnt = 0U;
    bool batch_dup = false;
    proto_flow_ctrl_t flow = PROTO_FLOW_OK;
    bool ok;
    int64_t dst_phase;
    uint8_t dst_sync_level;
    int16_t meas_err;
    sync_step_output_t step_out;
    uint8_t retired_local = 0U;

    if (out_was_lbt_busy != NULL)
    {
        *out_was_lbt_busy = false;
    }

    if (dst_id == SIM_SINK_ID)
    {
        ok = agg_arbiter_prepare_tx(&tx->agg,
                                    &tx->intra,
                                    dst_id,
                                    sched_ver,
                                    is_bypass,
                                    is_lrm,
                                    true,
                                    &frame);
        if (!ok)
        {
            return false;
        }
        sim_audit_arbiter_tier(w, tx, &frame);

        wlen = proto_encode_agg_data(&frame, wire, sizeof(wire));
        CHECK(wlen > 0U);
        if (is_lrm)
        {
            CHECK(wlen <= PROTO_AGG_MAX_LEN_LRM);
            CHECK(frame.record_count <= PROTO_AGG_MAX_RECORDS_LRM);
        }
        else
        {
            CHECK(wlen <= PROTO_AGG_MAX_LEN_50K);
        }
        ok = proto_decode_agg_data(wire, wlen, &rx_frame);
        CHECK(ok);
        if (rx_frame.sched_ver != w->sink.sched_ver)
        {
            w->sink.dual_version_tx_count++;
        }

        ok = bypass_dedup_filter_rx(&w->sink.dedup,
                                    &rx_frame,
                                    new_recs,
                                    &new_cnt,
                                    &batch_dup);
        CHECK(ok);

        flow = agg_arbiter_on_rx_batch(&w->sink.agg,
                                       (new_cnt > 0U) ? new_recs : NULL,
                                       new_cnt);
        if (flow == PROTO_FLOW_BUSY_HOLD)
        {
            w->sink.red_busy_hold_count++;
        }
        else
        {
            uint8_t k;

            ok = bypass_dedup_commit_rx(&w->sink.dedup,
                                        &rx_frame,
                                        (new_cnt > 0U) ? new_recs : NULL,
                                        new_cnt);
            CHECK(ok);
            for (k = 0U; k < new_cnt; k++)
            {
                sim_ledger_record_delivered(w, &new_recs[k], sf);
            }
        }

        dst_phase = 0LL;
        dst_sync_level = sync_loop_level(&w->sink.sync);
        meas_err = sim_measure_phase_err_ticks(tx, dst_phase);

        ack.flow_ctrl = flow;
        ack.is_bypass_ack = is_bypass;
        ack.echo_batch_seq = rx_frame.batch_seq;
        ack.sched_ver = w->sink.sched_ver;
        ack.sync_level = dst_sync_level;
        ack.phase_err_ticks = meas_err;

        wlen = proto_encode_chain_ack(&ack, wire, sizeof(wire));
        CHECK(wlen == PROTO_CHAIN_ACK_LEN);
        ok = proto_decode_chain_ack(wire, wlen, &rx_ack);
        CHECK(ok);
        CHECK(sched_ctrl_on_rx_sched_ver(&tx->sched, rx_ack.sched_ver));

        ok = agg_arbiter_on_chain_ack(&tx->agg,
                                      &tx->intra,
                                      &rx_ack,
                                      &retired_local);
        CHECK(ok);
        if (flow != PROTO_FLOW_BUSY_HOLD)
        {
            sim_local_track_mark_exited(w, tx->area_id, &frame, sf);
            if (w->r12_refill_at_60s &&
                tx->area_id == 12U &&
                intra_area_mgr_max_wait_age_sec(&tx->intra) >=
                AGG_LOCAL_AGE_HIGH_SEC)
            {
                uint8_t rs;

                w->r12_refill_at_60s = false;
                for (rs = 0U; rs < PROTO_MAX_SENSORS_PER_AREA; rs++)
                {
                    if (!tx->intra.slots[rs].pending)
                    {
                        CHECK(sim_inject_s_data(w,
                                                12U,
                                                (uint16_t)(850U + rs),
                                                rs,
                                                (int16_t)(2650 + rs * 10),
                                                5450U,
                                                true));
                        w->r12_reinjected_cnt++;
                    }
                }
            }
        }
        bypass_fsm_on_tx_ack(&tx->bypass, rx_ack.flow_ctrl);
        if (sync_loop_on_calib(&tx->sync,
                               rx_ack.sync_level,
                               rx_ack.phase_err_ticks,
                               &step_out))
        {
            sim_apply_phase_corr(tx, step_out.phase_corr_ticks);
            if (step_out.subsecinc_updated && !tx->first_slow_done)
            {
                tx->first_slow_done = true;
                tx->first_slow_resid_num = sim_residual_ppm_num(tx);
            }
        }
        return true;
    }

    /* Destination is a relay (1..12). */
    if (dst_id < 1U || dst_id > SIM_HOP_COUNT)
    {
        return false;
    }
    {
        sim_relay_t *dst = &w->relays[dst_id - 1U];

        /* Check S1 LBT busy before emitting on 50k bypass slot. */
        if (is_bypass && !is_lrm)
        {
            uint8_t skipped_idx = (uint8_t)(tx->hop_index + 1U);
            uint8_t sk_ver = 0U;
            uint8_t sk_ch = 0U;
            uint8_t my_ch = 0U;
            bool sk_s1 = false;

            (void)sched_query_slot_role(&tx->sched.active,
                                        sf,
                                        p_slot,
                                        true,
                                        &my_ch);
            if (skipped_idx < SIM_HOP_COUNT &&
                sim_is_relay_tx_active_at(w,
                                          skipped_idx,
                                          sf,
                                          p_slot,
                                          &sk_ver,
                                          &sk_ch,
                                          &sk_s1) &&
                sk_ch == my_ch &&
                sim_relay_has_pending_tx(&w->relays[skipped_idx]))
            {
                bool escalated = bypass_fsm_on_s1_lbt_busy(&tx->bypass);

                if (escalated)
                {
                    w->sink.wbyp_lbt_escalations++;
                    w->sink.lbt_slot_armed = true;
                    w->sink.lbt_slot_sf = sf;
                    w->sink.lbt_slot_p = p_slot;
                }
                if (out_was_lbt_busy != NULL)
                {
                    *out_was_lbt_busy = true;
                }
                return false;
            }
        }

        ok = agg_arbiter_prepare_tx(&tx->agg,
                                    &tx->intra,
                                    dst_id,
                                    sched_ver,
                                    is_bypass,
                                    is_lrm,
                                    true,
                                    &frame);
        if (!ok)
        {
            return false;
        }
        sim_audit_arbiter_tier(w, tx, &frame);

        wlen = proto_encode_agg_data(&frame, wire, sizeof(wire));
        CHECK(wlen > 0U);
        if (is_lrm)
        {
            CHECK(wlen <= PROTO_AGG_MAX_LEN_LRM);
            CHECK(frame.record_count <= PROTO_AGG_MAX_RECORDS_LRM);
            if (w->lrm_capture_active)
            {
                w->sink.lrm_frames_rx++;
                if ((uint32_t)wlen > w->sink.lrm_max_wire_len)
                {
                    w->sink.lrm_max_wire_len = (uint32_t)wlen;
                }
                if (w->sink.lrm_seq_count < 16U)
                {
                    w->sink.lrm_batch_seqs[w->sink.lrm_seq_count] =
                        (uint32_t)frame.batch_seq;
                    w->sink.lrm_rec_counts[w->sink.lrm_seq_count] =
                        frame.record_count;
                    w->sink.lrm_seq_count++;
                }
            }
        }
        else
        {
            CHECK(wlen <= PROTO_AGG_MAX_LEN_50K);
        }

        /* Record whether skipped node really transmitted on LBT slot. */
        if (w->sink.lbt_slot_armed &&
            tx->area_id == 6U &&
            sf == w->sink.lbt_slot_sf &&
            p_slot == w->sink.lbt_slot_p)
        {
            w->sink.lbt_skipped_tx_ok = true;
            w->sink.lbt_slot_armed = false;
        }

        /* Simulate RF loss: power off, half-dead RX, or S1 50k fade. */
        if (dst->power_off ||
            (dst->rx_dead_half && !is_bypass) ||
            (is_bypass && !is_lrm && tx->bypass_50k_fade))
        {
            bool changed = bypass_fsm_on_tx_timeout(&tx->bypass);

            if (changed &&
                bypass_fsm_tx_state(&tx->bypass) == BYPASS_TX_S1_50K)
            {
                tx->s1_entered_this_sf = true;
                tx->s1_trigger_slot = p_slot;
                tx->s1_trigger_sf = sf;
                tx->s1_switch_measured = false;
            }
            return false;
        }

        ok = proto_decode_agg_data(wire, wlen, &rx_frame);
        CHECK(ok);
        CHECK(sched_ctrl_on_rx_sched_ver(&dst->sched, rx_frame.sched_ver));

        ok = bypass_dedup_filter_rx(&dst->bypass,
                                    &rx_frame,
                                    new_recs,
                                    &new_cnt,
                                    &batch_dup);
        CHECK(ok);

        flow = agg_arbiter_on_rx_batch(&dst->agg,
                                       (new_cnt > 0U) ? new_recs : NULL,
                                       new_cnt);
        if (flow == PROTO_FLOW_BUSY_HOLD)
        {
            w->sink.red_busy_hold_count++;
        }
        else
        {
            ok = bypass_dedup_commit_rx(&dst->bypass,
                                        &rx_frame,
                                        (new_cnt > 0U) ? new_recs : NULL,
                                        new_cnt);
            CHECK(ok);
        }

        dst_phase = dst->phase_subticks;
        dst_sync_level = sync_loop_level(&dst->sync);
        meas_err = sim_measure_phase_err_ticks(tx, dst_phase);

        ack.flow_ctrl = flow;
        ack.is_bypass_ack = is_bypass;
        ack.echo_batch_seq = rx_frame.batch_seq;
        ack.sched_ver = dst->sched.active.sched_ver;
        ack.sync_level = dst_sync_level;
        ack.phase_err_ticks = meas_err;

        wlen = proto_encode_chain_ack(&ack, wire, sizeof(wire));
        CHECK(wlen == PROTO_CHAIN_ACK_LEN);
        ok = proto_decode_chain_ack(wire, wlen, &rx_ack);
        CHECK(ok);
        CHECK(sched_ctrl_on_rx_sched_ver(&tx->sched, rx_ack.sched_ver));

        if (is_bypass && !is_lrm &&
            tx->s1_entered_this_sf &&
            !tx->s1_switch_measured &&
            sf == tx->s1_trigger_sf)
        {
            tx->s1_switch_slot_delay = (uint8_t)(p_slot - tx->s1_trigger_slot);
            tx->s1_switch_measured = true;
        }

        ok = agg_arbiter_on_chain_ack(&tx->agg,
                                      &tx->intra,
                                      &rx_ack,
                                      &retired_local);
        CHECK(ok);
        if (flow != PROTO_FLOW_BUSY_HOLD)
        {
            sim_local_track_mark_exited(w, tx->area_id, &frame, sf);
        }
        bypass_fsm_on_tx_ack(&tx->bypass, rx_ack.flow_ctrl);
        if (sync_loop_is_locked(&dst->sync))
        {
            if (sync_loop_on_calib(&tx->sync,
                                   rx_ack.sync_level,
                                   rx_ack.phase_err_ticks,
                                   &step_out))
            {
                sim_apply_phase_corr(tx, step_out.phase_corr_ticks);
                if (step_out.subsecinc_updated && !tx->first_slow_done)
                {
                    tx->first_slow_done = true;
                    tx->first_slow_resid_num = sim_residual_ppm_num(tx);
                }
            }
        }
        return true;
    }
}

static void sim_sink_drain(sim_world_t *w, uint32_t sf)
{
    uint8_t i;
    uint8_t budget;
    uint8_t drained = 0U;

    if (!w->sink.throttle_enabled)
    {
        budget = AGG_QFWD_CAPACITY;
    }
    else if (w->sink.throttle_period_sf > 0U &&
             (sf % w->sink.throttle_period_sf) == 0U)
    {
        budget = w->sink.throttle_budget_per_sf;
    }
    else
    {
        budget = 0U;
    }

    for (i = 0U; i < budget; i++)
    {
        proto_agg_data_t out_f;
        proto_chain_ack_t ack;
        uint8_t k;
        uint8_t ret_loc = 0U;

        if (!agg_arbiter_prepare_tx(&w->sink.agg,
                                    NULL,
                                    0U,
                                    1U,
                                    false,
                                    false,
                                    false,
                                    &out_f))
        {
            break;
        }
        drained = (uint8_t)(drained + out_f.record_count);
        ack.flow_ctrl = PROTO_FLOW_OK;
        ack.is_bypass_ack = false;
        ack.echo_batch_seq = out_f.batch_seq;
        ack.sched_ver = 1U;
        ack.sync_level = 0U;
        ack.phase_err_ticks = 0;
        (void)agg_arbiter_on_chain_ack(&w->sink.agg, NULL, &ack, &ret_loc);
        for (k = 0U; k < out_f.record_count; k++)
        {
            /* Records already entered ledger on RX. */
        }
        if (w->sink.throttle_enabled && drained >= w->sink.throttle_cap)
        {
            break;
        }
    }
}

static void sim_step_phase2_wpipe(sim_world_t *w, uint32_t sf)
{
    uint8_t slot_count;
    uint8_t p;
    uint8_t i;
    uint8_t j;
    bool first_ver_seen = false;
    uint8_t ref_ver = 0U;

    slot_count = proto_is_wbyp_superframe(sf) ?
                 SCHED_SLOTS_PER_WBYP_SF :
                 SCHED_SLOTS_PER_NORMAL_SF;

    for (p = 0U; p < slot_count; p++)
    {
        uint8_t active_ver[SIM_HOP_COUNT];
        uint8_t active_ch[SIM_HOP_COUNT];
        bool active_tx[SIM_HOP_COUNT];
        bool active_s1[SIM_HOP_COUNT];

        /* Global superframe audit for dual-version TX and collisions. */
        for (i = 0U; i < SIM_HOP_COUNT; i++)
        {
            active_tx[i] = sim_is_relay_tx_active_at(w,
                                                     i,
                                                     sf,
                                                     p,
                                                     &active_ver[i],
                                                     &active_ch[i],
                                                     &active_s1[i]);
            if (active_tx[i])
            {
                if (!first_ver_seen)
                {
                    first_ver_seen = true;
                    ref_ver = active_ver[i];
                }
                else if (active_ver[i] != ref_ver)
                {
                    w->sink.dual_version_tx_count++;
                }
            }
        }

        for (i = 0U; i < SIM_HOP_COUNT; i++)
        {
            if (!active_tx[i])
            {
                continue;
            }
            for (j = (uint8_t)(i + 1U); j < SIM_HOP_COUNT; j++)
            {
                if (!active_tx[j])
                {
                    continue;
                }
                if (active_ch[i] == active_ch[j])
                {
                    /* S1 bypass node performs LBT before emitting. */
                    if (!(active_s1[i] && j == (uint8_t)(i + 1U)))
                    {
                        w->sink.cochannel_collision_count++;
                    }
                }
            }
        }

        /* Execute actual transmissions for active nodes in this micro-slot. */
        for (i = 0U; i < SIM_HOP_COUNT; i++)
        {
            sim_relay_t *r = &w->relays[i];
            bypass_tx_state_t bstate;
            uint16_t dst_id;
            bool is_bypass;
            bool lbt_busy = false;

            if (!active_tx[i])
            {
                continue;
            }
            bstate = bypass_fsm_tx_state(&r->bypass);
            if (bstate == BYPASS_TX_WBYP_LRM)
            {
                continue;
            }
            is_bypass = (bstate == BYPASS_TX_S1_50K);
            dst_id = bypass_fsm_active_dst(&r->bypass);
            (void)sim_deliver_agg_wire(w,
                                       r,
                                       dst_id,
                                       is_bypass,
                                       false,
                                       active_ver[i],
                                       p,
                                       sf,
                                       &lbt_busy);
        }
    }

    sim_sink_drain(w, sf);
}

static void sim_probe_exchange(sim_world_t *w, sim_relay_t *r)
{
    proto_keepalive_probe_t req;
    proto_keepalive_probe_t rx_req;
    proto_keepalive_probe_t rsp;
    proto_keepalive_probe_t rx_rsp;
    uint8_t wire[SIM_WIRE_MAX];
    size_t wlen;
    uint16_t prim = r->bypass.primary_dst;
    sim_relay_t *dst;
    bool ok;

    if (prim < 1U || prim > SIM_HOP_COUNT)
    {
        return;
    }
    dst = &w->relays[prim - 1U];

    req.subtype = PROTO_PROBE_LINK_PROBE;
    req.is_reply = false;
    req.hop_dst = prim;
    req.hop_src = r->area_id;
    req.probe_seq = r->probe_seq++;
    req.level_or_rssi = (int8_t)sync_loop_level(&r->sync);

    wlen = proto_encode_keepalive_probe(&req, wire, sizeof(wire));
    CHECK(wlen == PROTO_KEEPALIVE_PROBE_LEN);
    ok = proto_decode_keepalive_probe(wire, wlen, &rx_req);
    CHECK(ok);

    if (dst->power_off || dst->rx_dead_half)
    {
        bypass_fsm_on_link_probe_timeout(&r->bypass);
        return;
    }

    rsp.subtype = PROTO_PROBE_LINK_PROBE;
    rsp.is_reply = true;
    rsp.hop_dst = r->area_id;
    rsp.hop_src = prim;
    rsp.probe_seq = rx_req.probe_seq;
    rsp.level_or_rssi = r->link_probe_fwd_rssi;

    wlen = proto_encode_keepalive_probe(&rsp, wire, sizeof(wire));
    CHECK(wlen == PROTO_KEEPALIVE_PROBE_LEN);
    ok = proto_decode_keepalive_probe(wire, wlen, &rx_rsp);
    CHECK(ok);

    (void)bypass_fsm_on_link_probe_reply(&r->bypass,
                                         rx_rsp.level_or_rssi,
                                         r->link_probe_rev_rssi,
                                         agg_arbiter_has_inflight(&r->agg));
    if (r->bypass.switchback_pending &&
        bypass_fsm_tx_state(&r->bypass) != BYPASS_TX_NORMAL)
    {
        w->sink.saw_switchback_pending = true;
    }
}

static void sim_sync_exchange(sim_world_t *w,
                              sim_relay_t *r,
                              proto_probe_subtype_t subtype)
{
    proto_keepalive_probe_t req;
    proto_keepalive_probe_t rx_req;
    proto_keepalive_probe_t rsp;
    proto_keepalive_probe_t rx_rsp;
    uint8_t wire[SIM_WIRE_MAX];
    size_t wlen;
    uint16_t parent_id = bypass_fsm_active_dst(&r->bypass);
    int64_t parent_phase = 0LL;
    uint8_t parent_level = 0U;
    bool parent_ok = false;
    int16_t meas_err;
    sync_step_output_t step_out;
    bool ok;

    if (parent_id == SIM_SINK_ID)
    {
        parent_phase = 0LL;
        parent_level = sync_loop_level(&w->sink.sync);
        parent_ok = true;
    }
    else if (parent_id >= 1U && parent_id <= SIM_HOP_COUNT)
    {
        const sim_relay_t *pr = &w->relays[parent_id - 1U];

        if (!pr->power_off && sync_loop_is_locked(&pr->sync))
        {
            parent_phase = pr->phase_subticks;
            parent_level = sync_loop_level(&pr->sync);
            parent_ok = true;
        }
    }

    if (!parent_ok)
    {
        return;
    }

    req.subtype = subtype;
    req.is_reply = false;
    req.hop_dst = parent_id;
    req.hop_src = r->area_id;
    req.probe_seq = r->probe_seq++;
    req.level_or_rssi = (int8_t)sync_loop_level(&r->sync);

    wlen = proto_encode_keepalive_probe(&req, wire, sizeof(wire));
    CHECK(wlen == PROTO_KEEPALIVE_PROBE_LEN);
    ok = proto_decode_keepalive_probe(wire, wlen, &rx_req);
    CHECK(ok);

    meas_err = sim_measure_phase_err_ticks(r, parent_phase);

    rsp.subtype = subtype;
    rsp.is_reply = true;
    rsp.hop_dst = r->area_id;
    rsp.hop_src = parent_id;
    rsp.probe_seq = rx_req.probe_seq;
    rsp.level_or_rssi = (int8_t)parent_level;

    wlen = proto_encode_keepalive_probe(&rsp, wire, sizeof(wire));
    CHECK(wlen == PROTO_KEEPALIVE_PROBE_LEN);
    ok = proto_decode_keepalive_probe(wire, wlen, &rx_rsp);
    CHECK(ok);

    if (subtype == PROTO_PROBE_SYNC_VERIFY)
    {
        if (sync_loop_on_sync_verify(&r->sync,
                                     (uint8_t)rx_rsp.level_or_rssi,
                                     meas_err,
                                     &step_out))
        {
            sim_apply_phase_corr(r, step_out.phase_corr_ticks);
        }
        else if (step_out.phase_corr_ticks != 0)
        {
            sim_apply_phase_corr(r, step_out.phase_corr_ticks);
        }
    }
    else
    {
        if (sync_loop_on_calib(&r->sync,
                               (uint8_t)rx_rsp.level_or_rssi,
                               meas_err,
                               &step_out))
        {
            sim_apply_phase_corr(r, step_out.phase_corr_ticks);
            if (step_out.subsecinc_updated && !r->first_slow_done)
            {
                r->first_slow_done = true;
                r->first_slow_resid_num = sim_residual_ppm_num(r);
            }
        }
    }
}

static void sim_step_phase3_wbyp(sim_world_t *w, uint32_t sf)
{
    int8_t idx;

    if (!proto_is_wbyp_superframe(sf))
    {
        return;
    }

    /* Process from Sink-adjacent (R_12) outward for clean W_byp ordering. */
    for (idx = (int8_t)(SIM_HOP_COUNT - 1U); idx >= 0; idx--)
    {
        sim_relay_t *r = &w->relays[(uint8_t)idx];
        uint8_t ver = 0U;

        if (r->power_off)
        {
            continue;
        }

        if (bypass_fsm_use_lrm(&r->bypass) &&
            sync_loop_tx_allowed(&r->sync) &&
            sched_ctrl_tx_permitted(&r->sched, sf, &ver))
        {
            uint16_t dst_id = bypass_fsm_active_dst(&r->bypass);

            (void)sim_deliver_agg_wire(w,
                                       r,
                                       dst_id,
                                       true,
                                       true,
                                       ver,
                                       SCHED_SLOTS_PER_WBYP_SF,
                                       sf,
                                       NULL);
        }

        if (bypass_fsm_probe_due(&r->bypass))
        {
            sim_probe_exchange(w, r);
        }

        if (sync_loop_verify_allowed(&r->sync))
        {
            sim_sync_exchange(w, r, PROTO_PROBE_SYNC_VERIFY);
        }
        else if (sync_loop_keepalive_due(&r->sync))
        {
            sim_sync_exchange(w, r, PROTO_PROBE_KEEPALIVE_SYNC);
        }
    }
}

static void sim_run_cold_sync(sim_world_t *w, uint32_t *io_sf)
{
    uint8_t i;
    uint32_t step;

    for (i = 0U; i < SIM_HOP_COUNT; i++)
    {
        int32_t init_err = (int32_t)((sim_rng_next() % 2400U)) - 1200;

        w->relays[i].phase_subticks = (int64_t)init_err * SIM_SUBTICK_PER_TICK;
    }

    for (step = 0U; step < 90U; step++)
    {
        uint32_t sf = (*io_sf)++;

        sim_step_phase0(w, sf);
        sim_step_phase2_wpipe(w, sf);
        sim_step_phase3_wbyp(w, sf);
        if (sim_all_relays_locked(w))
        {
            break;
        }
    }
}

static void sim_real_sensor_step_sf(sim_world_t *w,
                                    sim_real_sensor_t *s,
                                    uint32_t sf)
{
    sensor_fsm_action_t act;
    uint32_t sf_start_tick = sf * (uint32_t)SIM_TICKS_PER_SF;
    uint32_t sf_end_tick = sf_start_tick + (uint32_t)SIM_TICKS_PER_SF;
    sim_relay_t *r = &w->relays[s->target_area_id - 1U];
    proto_area_bcn_t bcn;
    proto_area_bcn_t rx_bcn;
    proto_join_req_t rx_jreq;
    proto_join_rsp_t jrsp;
    proto_join_rsp_t rx_jrsp;
    proto_s_data_t sdata_chk;
    proto_s_ack_t sack;
    proto_s_ack_t rx_sack;
    uint8_t wire[SIM_WIRE_MAX];
    size_t wlen;
    bool ok;
    uint8_t guard;

    for (guard = 0U; guard < 4U; guard++)
    {
        sensor_fsm_state_t st = sensor_fsm_get_state(&s->fsm);

        if (st == SENSOR_FSM_STEADY_L1 || st == SENSOR_FSM_RETRY_L2)
        {
            if (TIME_AFTER_EQ(s->fsm.next_wake_tick, sf_end_tick))
            {
                return;
            }
            s->rat_tick = s->fsm.next_wake_tick;
        }
        else if (st == SENSOR_FSM_CHARGE_WAIT || st == SENSOR_FSM_SCAN_BCN)
        {
            if (s->fsm.recharge_pending &&
                TIME_AFTER_EQ(s->fsm.next_wake_tick, sf_end_tick))
            {
                return;
            }
            s->rat_tick = sf_start_tick;
        }
        else
        {
            s->rat_tick = sf_start_tick;
        }

        ok = sensor_fsm_step(&s->fsm, s->rat_tick, 4600000U, &act);
        if (!ok)
        {
            return;
        }

        if (act.type == SENSOR_ACT_SLEEP)
        {
            return;
        }
        if (act.type == SENSOR_ACT_SNIFF_BCN)
        {
            if (act.channel == r->intra.local_ch &&
                sync_loop_bcn_allowed(&r->sync))
            {
                ok = intra_area_mgr_build_bcn(&r->intra,
                                              (uint16_t)sf,
                                              r->sched.active.sched_ver,
                                              (uint16_t)(sf & 0xFFFFU),
                                              true,
                                              &bcn);
                CHECK(ok);
                wlen = proto_encode_area_bcn(&bcn, wire, sizeof(wire));
                CHECK(wlen == PROTO_AREA_BCN_LEN);
                ok = proto_decode_area_bcn(wire, wlen, &rx_bcn);
                CHECK(ok);
                (void)sensor_fsm_on_bcn_rx(&s->fsm,
                                           &rx_bcn,
                                           -68,
                                           sf_start_tick +
                                           SENSOR_L0_BCN_SFD_OFFSET_TICKS);
            }
            return;
        }
        if (act.type == SENSOR_ACT_TX_JOIN_REQ)
        {
            ok = proto_decode_join_req(act.tx_buf, act.tx_len, &rx_jreq);
            CHECK(ok);
            ok = intra_area_mgr_on_join_req(&r->intra, &rx_jreq, 0, &jrsp);
            CHECK(ok && jrsp.accepted);
            wlen = proto_encode_join_rsp(&jrsp, wire, sizeof(wire));
            CHECK(wlen == PROTO_JOIN_RSP_LEN);
            ok = proto_decode_join_rsp(wire, wlen, &rx_jrsp);
            CHECK(ok && rx_jrsp.accepted);
            ok = sensor_fsm_on_join_rsp(&s->fsm, &rx_jrsp, sf_start_tick);
            CHECK(ok);
            s->joined = true;
            return;
        }
        if (act.type == SENSOR_ACT_SAMPLE_AND_TX_DATA)
        {
            int16_t temp = (int16_t)(2500 + (int16_t)(s->target_area_id * 15U));
            uint16_t hum = (uint16_t)(5200U + (uint16_t)s->reports_sent);

            if (act.need_sample)
            {
                ok = sensor_fsm_set_measurement(&s->fsm, temp, hum);
                CHECK(ok);
            }
            wlen = sensor_fsm_build_s_data(&s->fsm, wire, sizeof(wire));
            CHECK(wlen == PROTO_S_DATA_LEN);
            ok = proto_decode_s_data(wire, wlen, &sdata_chk);
            CHECK(ok);
            ok = intra_area_mgr_on_s_data_raw(&r->intra,
                                              wire,
                                              wlen,
                                              0,
                                              &sack);
            CHECK(ok && !sack.rejoin_req);
            wlen = proto_encode_s_ack(&sack, wire, sizeof(wire));
            CHECK(wlen == PROTO_S_ACK_LEN);
            ok = proto_decode_s_ack(wire, wlen, &rx_sack);
            CHECK(ok);
            ok = sensor_fsm_on_s_ack(&s->fsm, &rx_sack, s->rat_tick);
            CHECK(ok);
            s->reports_sent++;
            s->reports_acked++;
            sim_ledger_record_sent(&w->sink,
                                   sdata_chk.record.area_id,
                                   sdata_chk.record.sensor_id,
                                   sdata_chk.record.seq12,
                                   sf);
            return;
        }
    }
}

/* ================= Scenario 1: Normal 12-hop & Multi-hop Sync ============= */
static void test_scenario_1_normal_12hop(void)
{
    sim_world_t *w = &g_world;
    sim_real_sensor_t sensors[SIM_SENSOR_NODES];
    uint16_t sensor_areas[SIM_SENSOR_NODES] = { 1U, 6U, 12U };
    uint32_t sf = 0U;
    uint32_t cold_lock_sf = 0U;
    uint32_t t;
    uint8_t i;
    uint8_t total_sync_lost = 0U;
    uint32_t real_reports_total = 0U;
    int64_t r12_ppm_num;
    int64_t r10_ppm_num;
    bool ok;

    printf("\n--- Scenario 1: Normal 12-hop Pipeline & Multi-hop Sync ---\n");
    sim_world_init(w, SCHED_M_DEFAULT, 1U, 2000U);

    /* Cold-start multi-hop reverse SYNC_VERIFY unlock. */
    sim_run_cold_sync(w, &sf);
    cold_lock_sf = sf;
    CHECK(sim_all_relays_locked(w));
    for (i = 0U; i < SIM_HOP_COUNT; i++)
    {
        uint8_t expected_level = (uint8_t)(SIM_HOP_COUNT - i);

        CHECK(sync_loop_level(&w->relays[i].sync) == expected_level);
    }

    /* Apply crystal drifts (+35 ppm on R_12, -45 ppm on R_10). */
    w->relays[11].true_ppm = 35;
    w->relays[10].true_ppm = 0;
    w->relays[9].true_ppm = -45;

    /* Initialize 3 real sensor_fsm nodes (Area 1, Area 6, Area 12). */
    for (i = 0U; i < SIM_SENSOR_NODES; i++)
    {
        sensor_fsm_config_t cfg;

        memset(&sensors[i], 0, sizeof(sensors[i]));
        sensors[i].target_area_id = sensor_areas[i];
        sensors[i].sensor_id = (uint16_t)(100U + sensor_areas[i]);
        sensors[i].rat_tick = sf * (uint32_t)SIM_TICKS_PER_SF;
        sensor_fsm_config_init(&cfg, sensors[i].sensor_id);
        cfg.sniff_window_ms = SENSOR_SNIFF_WIN_HALF_MS;
        ok = sensor_fsm_init(&sensors[i].fsm, &cfg, sensors[i].rat_tick);
        CHECK(ok);
    }

    /* Warm-up phase so all 3 real sensors finish scanning and JOIN_REQ/RSP. */
    for (t = 0U; t < 120U; t++)
    {
        uint32_t cur_sf = sf++;

        sim_step_phase0(w, cur_sf);
        for (i = 0U; i < SIM_SENSOR_NODES; i++)
        {
            sim_real_sensor_step_sf(w, &sensors[i], cur_sf);
        }
        sim_step_phase2_wpipe(w, cur_sf);
        sim_step_phase3_wbyp(w, cur_sf);
        if (sensors[0].joined && sensors[1].joined && sensors[2].joined)
        {
            break;
        }
    }
    CHECK(sensors[0].joined && sensors[1].joined && sensors[2].joined);

    /* Reset steady-state counters and drift measurement flags. */
    w->sink.delivered_count = 0U;
    w->sink.dup_delivered_count = 0U;
    w->sink.sent_count = 0U;
    w->sink.sent_used = 0U;
    w->sink.deliv_used = 0U;
    w->sink.max_e2e_sf = 0U;
    w->sink.dual_version_tx_count = 0U;
    w->sink.cochannel_collision_count = 0U;
    w->steady_audit_sync = true;
    for (i = 0U; i < SIM_SENSOR_NODES; i++)
    {
        sensors[i].reports_sent = 0U;
    }
    w->relays[11].first_slow_done = false;
    w->relays[9].first_slow_done = false;

    /* Steady-state run for 180 s (6 reporting cycles of 30 s). */
    for (t = 0U; t < 180U; t++)
    {
        uint32_t cur_sf = sf++;
        uint8_t a;

        sim_step_phase0(w, cur_sf);

        /* Real sensor_fsm nodes. */
        for (i = 0U; i < SIM_SENSOR_NODES; i++)
        {
            sim_real_sensor_step_sf(w, &sensors[i], cur_sf);
        }

        /* Batch wire-encoded local loads across all 12 areas every 30 s. */
        for (a = 1U; a <= SIM_HOP_COUNT; a++)
        {
            if ((t % 30U) == (uint32_t)(a % 12U))
            {
                (void)sim_inject_s_data(w,
                                        a,
                                        (uint16_t)(200U + a),
                                        0U,
                                        (int16_t)(2400 + a * 10),
                                        5100U,
                                        true);
            }
        }

        sim_step_phase2_wpipe(w, cur_sf);
        sim_step_phase3_wbyp(w, cur_sf);
    }

    /* Flush one final superframe so t=179 injections complete pipeline. */
    {
        uint32_t cur_sf = sf++;

        sim_step_phase0(w, cur_sf);
        sim_step_phase2_wpipe(w, cur_sf);
        sim_step_phase3_wbyp(w, cur_sf);
    }

    for (i = 0U; i < SIM_HOP_COUNT; i++)
    {
        total_sync_lost = (uint8_t)(total_sync_lost +
                                    w->relays[i].sync_lost_in_steady);
    }
    for (i = 0U; i < SIM_SENSOR_NODES; i++)
    {
        real_reports_total += sensors[i].reports_sent;
    }

    r12_ppm_num = sim_residual_ppm_num(&w->relays[11]);
    r10_ppm_num = sim_residual_ppm_num(&w->relays[9]);

    CHECK(real_reports_total >= 15U);
    CHECK(w->sink.sent_count > 0U);
    CHECK(w->sink.delivered_count == w->sink.sent_count);
    CHECK(w->sink.dup_delivered_count == 0U);
    CHECK(w->sink.cochannel_collision_count == 0U);
    CHECK(w->sink.dual_version_tx_count == 0U);
    CHECK(total_sync_lost == 0U);
    CHECK(w->sink.max_e2e_sf <= 1U);
    CHECK(w->relays[11].first_slow_done);
    CHECK(w->relays[9].first_slow_done);
    CHECK(sim_abs_i64(r12_ppm_num) < 3LL * SIM_SUBSECINC_DENOM);
    CHECK(sim_abs_i64(r10_ppm_num) < 3LL * SIM_SUBSECINC_DENOM);

    printf("  Cold-start locked in sf=%lu, levels R12=%u..R1=%u\n",
           (unsigned long)cold_lock_sf,
           (unsigned)sync_loop_level(&w->relays[11].sync),
           (unsigned)sync_loop_level(&w->relays[0].sync));
    printf("  Real sensor_fsm reports=%lu, sent=%lu, deliv=%lu, dup=%lu\n",
           (unsigned long)real_reports_total,
           (unsigned long)w->sink.sent_count,
           (unsigned long)w->sink.delivered_count,
           (unsigned long)w->sink.dup_delivered_count);
    printf("  max_e2e_sf=%lu, collisions=%lu, sync_lost=%u\n",
           (unsigned long)w->sink.max_e2e_sf,
           (unsigned long)w->sink.cochannel_collision_count,
           (unsigned)total_sync_lost);
    printf("  R12(+35ppm) offset=%ld (resid=%.2f ppm), "
           "R10(-45ppm) offset=%ld (resid=%.2f ppm)\n",
           (long)sync_loop_subsecinc_offset(&w->relays[11].sync),
           (double)r12_ppm_num / (double)SIM_SUBSECINC_DENOM,
           (long)sync_loop_subsecinc_offset(&w->relays[9].sync),
           (double)r10_ppm_num / (double)SIM_SUBSECINC_DENOM);
}

/* ============= Scenario 2: R_6 Power Off -> S1 50k Fast Bypass ============ */
static void test_scenario_2_power_off_s1(void)
{
    sim_world_t *w = &g_world;
    uint32_t sf = 0U;
    uint32_t t;
    uint8_t level_before;
    uint8_t level_after;
    sim_relay_t *r5;

    printf("\n--- Scenario 2: R_6 Power Off -> S1 50k Fast Bypass ---\n");
    sim_world_init(w, SCHED_M_DEFAULT, 1U, 2000U);
    sim_run_cold_sync(w, &sf);
    CHECK(sim_all_relays_locked(w));

    /* Align fault_sf so sf % 3 == 0 (full 30 micro-slots in W_pipe). */
    while ((sf % 3U) != 0U)
    {
        uint32_t cur_sf = sf++;

        sim_step_phase0(w, cur_sf);
        sim_step_phase2_wpipe(w, cur_sf);
        sim_step_phase3_wbyp(w, cur_sf);
    }

    r5 = &w->relays[4];
    level_before = sync_loop_level(&r5->sync);
    CHECK(level_before == 8U);

    w->bypass_origin_area_min = 1U;
    w->bypass_origin_area_max = 5U;
    w->bypass_sent = 0U;
    w->bypass_delivered = 0U;
    w->count_bypass_flow = true;

    /* Inject power off on R_6 (idx 5). */
    w->relays[5].power_off = true;

    /* Run 70 s with traffic from R_1..R_5 flowing through R_5 -> R_7. */
    for (t = 0U; t < 70U; t++)
    {
        uint32_t cur_sf = sf++;
        uint8_t a;

        sim_step_phase0(w, cur_sf);
        if (t == 0U || (t % 10U) == 0U)
        {
            for (a = 1U; a <= 5U; a++)
            {
                (void)sim_inject_s_data(w,
                                        a,
                                        (uint16_t)(300U + a),
                                        0U,
                                        2600,
                                        5000U,
                                        true);
            }
        }
        sim_step_phase2_wpipe(w, cur_sf);
        sim_step_phase3_wbyp(w, cur_sf);
    }

    /* Flush one superframe. */
    {
        uint32_t cur_sf = sf++;

        sim_step_phase0(w, cur_sf);
        sim_step_phase2_wpipe(w, cur_sf);
        sim_step_phase3_wbyp(w, cur_sf);
    }

    level_after = sync_loop_level(&r5->sync);

    CHECK(bypass_fsm_tx_state(&r5->bypass) == BYPASS_TX_S1_50K);
    CHECK(r5->s1_switch_measured);
    CHECK(r5->s1_switch_slot_delay <= 4U);
    CHECK(level_after == 7U);
    CHECK(w->bypass_sent > 0U);
    CHECK(w->bypass_delivered == w->bypass_sent);
    CHECK(w->sink.dup_delivered_count == 0U);
    CHECK(bypass_fsm_sustained_60s(&r5->bypass));

    sched_ctrl_on_bypass_sustained(&r5->sched, true);
    CHECK(r5->sched.recompute_needed);
    CHECK(r5->sched.recompute_reason == SCHED_RECOMPUTE_BYPASS_60S);

    printf("  R5 state=%u (S1_50K=1), switch_delay=%u slots (%u ms)\n",
           (unsigned)bypass_fsm_tx_state(&r5->bypass),
           (unsigned)r5->s1_switch_slot_delay,
           (unsigned)(r5->s1_switch_slot_delay * 30U));
    printf("  R5 sync_level %u -> %u, bypass_sent=%lu, deliv=%lu, dup=%lu\n",
           (unsigned)level_before,
           (unsigned)level_after,
           (unsigned long)w->bypass_sent,
           (unsigned long)w->bypass_delivered,
           (unsigned long)w->sink.dup_delivered_count);
    printf("  sustained_60s=%u, recompute_reason=%u\n",
           (unsigned)bypass_fsm_sustained_60s(&r5->bypass),
           (unsigned)r5->sched.recompute_reason);
}

/* ====== Scenario 3: R_6 Half-Dead + Fade -> LRM Split & Switchback ======== */
static void test_scenario_3_half_dead_lrm_switchback(void)
{
    sim_world_t *w = &g_world;
    uint32_t sf = 0U;
    uint32_t t;
    uint8_t k;
    sim_relay_t *r5;
    sim_relay_t *r6;
    proto_record_t qrecs[4];
    proto_record_t r6_recs[24];
    proto_record_t sb_recs[6];
    bool injected_sb_batch = false;

    printf("\n--- Scenario 3A: R_6 Half-Dead -> LRM 4+3 & Switchback ---\n");
    sim_world_init(w, SCHED_M_DEFAULT, 1U, 2000U);
    sim_run_cold_sync(w, &sf);
    CHECK(sim_all_relays_locked(w));

    r5 = &w->relays[4];
    r6 = &w->relays[5];

    /* Align to sf % 3 == 0 so R_5 tries 3x primary + S1 LBT busy cleanly. */
    while ((sf % 3U) != 0U)
    {
        uint32_t cur_sf = sf++;

        sim_step_phase0(w, cur_sf);
        sim_step_phase2_wpipe(w, cur_sf);
        sim_step_phase3_wbyp(w, cur_sf);
    }

    /* Preload R_5 with k=7 backlog: 4 Q_fwd records + 3 local LSlot records. */
    for (k = 0U; k < 4U; k++)
    {
        qrecs[k].area_id = (uint16_t)(k + 1U);
        qrecs[k].sensor_id = (uint16_t)(400U + k);
        qrecs[k].temp_centi_c = (int16_t)(2700 + k * 5);
        qrecs[k].hum_centi_pct = 5300U;
        qrecs[k].seq12 = (uint16_t)(10U + k);
        qrecs[k].age4 = 0U;
        sim_ledger_record_sent(&w->sink,
                               qrecs[k].area_id,
                               qrecs[k].sensor_id,
                               qrecs[k].seq12,
                               sf);
    }
    CHECK(agg_arbiter_on_rx_batch(&r5->agg, qrecs, 4U) == PROTO_FLOW_OK);
    for (k = 0U; k < 3U; k++)
    {
        CHECK(sim_inject_s_data(w,
                                5U,
                                (uint16_t)(500U + k),
                                k,
                                (int16_t)(2800 + k * 5),
                                5400U,
                                true));
    }

    /* Preload R_6 with 24 records (3 full 8-rec batches) so B->C is busy. */
    for (k = 0U; k < 24U; k++)
    {
        r6_recs[k].area_id = 6U;
        r6_recs[k].sensor_id = (uint16_t)(600U + k);
        r6_recs[k].temp_centi_c = (int16_t)(2650 + k);
        r6_recs[k].hum_centi_pct = 5100U;
        r6_recs[k].seq12 = (uint16_t)(50U + k);
        r6_recs[k].age4 = 0U;
        sim_ledger_record_sent(&w->sink,
                               r6_recs[k].area_id,
                               r6_recs[k].sensor_id,
                               r6_recs[k].seq12,
                               sf);
    }
    CHECK(agg_arbiter_on_rx_batch(&r6->agg, r6_recs, 24U) == PROTO_FLOW_OK);

    /* Inject half-dead R_6 (drops R_5->R_6, still transmits R_6->R_7). */
    r6->rx_dead_half = true;
    w->lrm_capture_active = true;

    for (t = 0U; t < 12U; t++)
    {
        uint32_t cur_sf = sf++;

        sim_step_phase0(w, cur_sf);
        sim_step_phase2_wpipe(w, cur_sf);
        sim_step_phase3_wbyp(w, cur_sf);
    }

    CHECK(bypass_fsm_tx_state(&r5->bypass) == BYPASS_TX_WBYP_LRM);
    CHECK(w->sink.wbyp_lbt_escalations >= 1U);
    CHECK(w->sink.lbt_skipped_tx_ok);
    CHECK(w->sink.lrm_frames_rx >= 2U);
    CHECK(w->sink.lrm_rec_counts[0] == 4U);
    CHECK(w->sink.lrm_rec_counts[1] == 3U);
    CHECK(w->sink.lrm_max_wire_len <= PROTO_AGG_MAX_LEN_LRM);
    CHECK(w->sink.lrm_seq_count >= 2U);
    CHECK(w->sink.lrm_batch_seqs[0] != w->sink.lrm_batch_seqs[1]);
    CHECK(w->sink.delivered_count == w->sink.sent_count);
    CHECK(w->sink.dup_delivered_count == 0U);
    w->lrm_capture_active = false;

    /* Recovery phase 1: weak RSSI (-92 dBm < -85 dBm) for 40 s. */
    r6->rx_dead_half = false;
    r5->link_probe_fwd_rssi = -92;
    r5->link_probe_rev_rssi = -92;
    for (t = 0U; t < 40U; t++)
    {
        uint32_t cur_sf = sf++;

        sim_step_phase0(w, cur_sf);
        sim_step_phase2_wpipe(w, cur_sf);
        sim_step_phase3_wbyp(w, cur_sf);
    }
    CHECK(r5->bypass.switchback_count == 0U);
    CHECK(bypass_fsm_tx_state(&r5->bypass) == BYPASS_TX_WBYP_LRM);

    /* Recovery phase 2: strong RSSI (-78 dBm) + k=6 inflight drain. */
    r5->link_probe_fwd_rssi = -78;
    r5->link_probe_rev_rssi = -78;
    {
        uint8_t strong_probes_seen = 0U;

        for (t = 0U; t < 45U; t++)
        {
            uint32_t cur_sf = sf++;
            bool probe_this_sf;

            sim_step_phase0(w, cur_sf);
            sim_step_phase2_wpipe(w, cur_sf);

            probe_this_sf = (bypass_fsm_tx_state(&r5->bypass) !=
                             BYPASS_TX_NORMAL) &&
                            proto_is_wbyp_superframe(cur_sf) &&
                            bypass_fsm_probe_due(&r5->bypass);

            /* Inject k=6 before the threshold-crossing strong probe. */
            if (probe_this_sf)
            {
                strong_probes_seen++;
                if (strong_probes_seen == 2U && !injected_sb_batch)
                {
                    proto_agg_data_t staged_f;

                    for (k = 0U; k < 6U; k++)
                    {
                        sb_recs[k].area_id = 5U;
                        sb_recs[k].sensor_id = (uint16_t)(550U + k);
                        sb_recs[k].temp_centi_c = (int16_t)(2710 + k);
                        sb_recs[k].hum_centi_pct = 5200U;
                        sb_recs[k].seq12 = (uint16_t)(200U + k);
                        sb_recs[k].age4 = 0U;
                        sim_ledger_record_sent(&w->sink,
                                               sb_recs[k].area_id,
                                               sb_recs[k].sensor_id,
                                               sb_recs[k].seq12,
                                               cur_sf);
                    }
                    CHECK(agg_arbiter_on_rx_batch(&r5->agg, sb_recs, 6U) ==
                          PROTO_FLOW_OK);
                    /* Stage k=6 as one inflight batch so LRM splits 4+2. */
                    CHECK(agg_arbiter_prepare_tx(&r5->agg,
                                                 &r5->intra,
                                                 7U,
                                                 1U,
                                                 true,
                                                 false,
                                                 false,
                                                 &staged_f));
                    CHECK(staged_f.record_count == 6U);
                    injected_sb_batch = true;
                }
            }

            sim_step_phase3_wbyp(w, cur_sf);
        }
    }

    CHECK(injected_sb_batch);
    CHECK(w->sink.saw_switchback_pending);
    CHECK(r5->bypass.switchback_count == 1U);
    CHECK(bypass_fsm_tx_state(&r5->bypass) == BYPASS_TX_NORMAL);
    CHECK(r5->bypass.switchback_cooldown_sec > 0U);

    /* Post-switchback normal primary TX verification (R_5->R_6->R_7->Sink). */
    CHECK(sim_inject_s_data(w, 5U, 580U, 3U, 2750, 5250U, true));
    CHECK(sim_inject_s_data(w, 5U, 581U, 4U, 2755, 5255U, true));
    for (t = 0U; t < 4U; t++)
    {
        uint32_t cur_sf = sf++;

        sim_step_phase0(w, cur_sf);
        sim_step_phase2_wpipe(w, cur_sf);
        sim_step_phase3_wbyp(w, cur_sf);
    }
    CHECK(bypass_fsm_tx_state(&r5->bypass) == BYPASS_TX_NORMAL);
    CHECK(w->sink.delivered_count == w->sink.sent_count);
    CHECK(w->sink.dup_delivered_count == 0U);

    printf("  lbt_esc=%lu, skipped_tx_ok=%u, lrm_frames=%lu, "
           "recs=%u+%u, max_wire=%lu B, seqs=%lu/%lu\n",
           (unsigned long)w->sink.wbyp_lbt_escalations,
           (unsigned)w->sink.lbt_skipped_tx_ok,
           (unsigned long)w->sink.lrm_frames_rx,
           (unsigned)w->sink.lrm_rec_counts[0],
           (unsigned)w->sink.lrm_rec_counts[1],
           (unsigned long)w->sink.lrm_max_wire_len,
           (unsigned long)w->sink.lrm_batch_seqs[0],
           (unsigned long)w->sink.lrm_batch_seqs[1]);
    printf("  sb_pending=%u, sb_cnt=%u, cooldown=%u s, "
           "sent=%lu, deliv=%lu, dup=%lu\n",
           (unsigned)w->sink.saw_switchback_pending,
           (unsigned)r5->bypass.switchback_count,
           (unsigned)r5->bypass.switchback_cooldown_sec,
           (unsigned long)w->sink.sent_count,
           (unsigned long)w->sink.delivered_count,
           (unsigned long)w->sink.dup_delivered_count);

    /* Scenario 3B: pure S1 50k deep fade (R_6 silent, LBT clear). */
    printf("\n--- Scenario 3B: Pure S1 50k Deep Fade -> W_byp LRM ---\n");
    sf = 0U;
    sim_world_init(w, SCHED_M_DEFAULT, 1U, 2000U);
    sim_run_cold_sync(w, &sf);
    CHECK(sim_all_relays_locked(w));

    r5 = &w->relays[4];
    r6 = &w->relays[5];
    while ((sf % 3U) != 0U)
    {
        uint32_t cur_sf = sf++;

        sim_step_phase0(w, cur_sf);
        sim_step_phase2_wpipe(w, cur_sf);
        sim_step_phase3_wbyp(w, cur_sf);
    }

    r6->power_off = true;
    r5->bypass_50k_fade = true;
    for (k = 0U; k < 3U; k++)
    {
        CHECK(sim_inject_s_data(w,
                                5U,
                                (uint16_t)(590U + k),
                                k,
                                (int16_t)(2810 + k),
                                5300U,
                                true));
    }
    for (t = 0U; t < 15U; t++)
    {
        uint32_t cur_sf = sf++;

        sim_step_phase0(w, cur_sf);
        sim_step_phase2_wpipe(w, cur_sf);
        sim_step_phase3_wbyp(w, cur_sf);
    }
    CHECK(w->sink.wbyp_lbt_escalations == 0U);
    CHECK(bypass_fsm_tx_state(&r5->bypass) == BYPASS_TX_WBYP_LRM);
    CHECK(w->sink.delivered_count == w->sink.sent_count);
    CHECK(w->sink.dup_delivered_count == 0U);

    printf("  lbt_esc=%lu, state=%u (WBYP_LRM=2), "
           "sent=%lu, deliv=%lu, dup=%lu\n",
           (unsigned long)w->sink.wbyp_lbt_escalations,
           (unsigned)bypass_fsm_tx_state(&r5->bypass),
           (unsigned long)w->sink.sent_count,
           (unsigned long)w->sink.delivered_count,
           (unsigned long)w->sink.dup_delivered_count);
}

/* ====== Scenario 4: Burst Flood + Red-Zone BUSY_HOLD & 9-Slot Exit ======== */
static void test_scenario_4_congestion_red_zone(void)
{
    sim_world_t *w = &g_world;
    uint32_t sf = 0U;
    uint32_t t;
    uint8_t i;
    uint8_t s;
    uint32_t total_bypass_enters = 0U;
    uint32_t local_pending_left = 0U;
    uint32_t local_missing_sink = 0U;
    uint32_t local_total = 0U;
    bool tested_red_dup_m0 = false;

    printf("\n--- Scenario 4: Burst Flood + Red-Zone BUSY_HOLD ---\n");
    sim_world_init(w, SCHED_M_DEFAULT, 1U, 2000U);
    sim_run_cold_sync(w, &sf);
    CHECK(sim_all_relays_locked(w));

    /* Pre-saturate R_12 Q_fwd directly to RED zone (>=56) to test m==0 dup. */
    {
        proto_record_t fill_rec;
        proto_agg_data_t dup_frame;
        proto_agg_data_t rx_dup;
        proto_record_t out_new[PROTO_AGG_MAX_RECORDS_50K];
        proto_chain_ack_t ack;
        proto_chain_ack_t rx_ack;
        uint8_t wire[SIM_WIRE_MAX];
        uint8_t new_cnt = 0U;
        bool batch_dup = false;
        size_t wlen;
        proto_flow_ctrl_t fctrl;

        fill_rec.area_id = 1U;
        fill_rec.sensor_id = 900U;
        fill_rec.temp_centi_c = 2500;
        fill_rec.hum_centi_pct = 5000U;
        fill_rec.seq12 = 1U;
        fill_rec.age4 = 0U;

        /* Commit first batch into R_12 dedup table. */
        dup_frame.is_bypass = false;
        dup_frame.is_lrm = false;
        dup_frame.rate_200k = false;
        dup_frame.sched_ver = 1U;
        dup_frame.hop_dst = 12U;
        dup_frame.hop_src = 11U;
        dup_frame.batch_seq = 77U;
        dup_frame.record_count = 1U;
        dup_frame.records[0] = fill_rec;

        wlen = proto_encode_agg_data(&dup_frame, wire, sizeof(wire));
        CHECK(wlen > 0U);
        CHECK(proto_decode_agg_data(wire, wlen, &rx_dup));
        CHECK(bypass_dedup_filter_rx(&w->relays[11].bypass,
                                     &rx_dup,
                                     out_new,
                                     &new_cnt,
                                     &batch_dup));
        CHECK(new_cnt == 1U);
        CHECK(agg_arbiter_on_rx_batch(&w->relays[11].agg,
                                      out_new,
                                      new_cnt) == PROTO_FLOW_OK);
        CHECK(bypass_dedup_commit_rx(&w->relays[11].bypass,
                                     &rx_dup,
                                     out_new,
                                     new_cnt));

        /* Fill R_12 Q_fwd up to RED zone (57 total). */
        for (i = 0U; i < 56U; i++)
        {
            proto_record_t rfill = fill_rec;

            rfill.sensor_id = (uint16_t)(901U + i);
            rfill.seq12 = (uint16_t)(10U + i);
            (void)agg_arbiter_on_rx_batch(&w->relays[11].agg, &rfill, 1U);
        }
        CHECK(agg_arbiter_flow_zone(&w->relays[11].agg) ==
              PROTO_FLOW_BUSY_HOLD);

        /* Re-send exact duplicate batch while R_12 is in RED zone. */
        wlen = proto_encode_agg_data(&dup_frame, wire, sizeof(wire));
        CHECK(wlen > 0U);
        CHECK(proto_decode_agg_data(wire, wlen, &rx_dup));
        CHECK(bypass_dedup_filter_rx(&w->relays[11].bypass,
                                     &rx_dup,
                                     out_new,
                                     &new_cnt,
                                     &batch_dup));
        CHECK(new_cnt == 0U && batch_dup);
        fctrl = agg_arbiter_on_rx_batch(&w->relays[11].agg, NULL, 0U);
        CHECK(fctrl == PROTO_FLOW_OK);
        CHECK(bypass_dedup_commit_rx(&w->relays[11].bypass,
                                     &rx_dup,
                                     NULL,
                                     0U));
        ack.flow_ctrl = fctrl;
        ack.is_bypass_ack = false;
        ack.echo_batch_seq = rx_dup.batch_seq;
        ack.sched_ver = 1U;
        ack.sync_level = sync_loop_level(&w->relays[11].sync);
        ack.phase_err_ticks = 0;
        wlen = proto_encode_chain_ack(&ack, wire, sizeof(wire));
        CHECK(wlen == PROTO_CHAIN_ACK_LEN);
        CHECK(proto_decode_chain_ack(wire, wlen, &rx_ack));
        CHECK(rx_ack.flow_ctrl == PROTO_FLOW_OK);
        tested_red_dup_m0 = true;

        /* Reset R_12 queue and Sink for the live burst-flood phase. */
        CHECK(agg_arbiter_init(&w->relays[11].agg, 12U));
        CHECK(bypass_fsm_init(&w->relays[11].bypass,
                              SIM_SINK_ID,
                              0U,
                              false,
                              SIM_STRONG_RSSI_THR));
    }
    CHECK(tested_red_dup_m0);

    /* Configure live sustained congestion to exercise 6:2 -> 4:4 -> 0:8. */
    w->sink.red_busy_hold_count = 0U;
    w->track_local_r11_r12 = true;
    w->tier_audit_active = true;
    w->r12_refill_at_60s = true;
    w->sink.throttle_enabled = true;
    w->sink.throttle_period_sf = 1U;
    w->sink.throttle_budget_per_sf = 0U;
    w->sink.throttle_cap = 8U;

    /* Preload Sink Q_fwd to RED (56) and R_12 Q_fwd with 48 upstream items. */
    for (i = 0U; i < AGG_FLOW_RED_THRESHOLD; i++)
    {
        proto_record_t sf_rec;

        sf_rec.area_id = 1U;
        sf_rec.sensor_id = (uint16_t)(1200U + i);
        sf_rec.temp_centi_c = 2400;
        sf_rec.hum_centi_pct = 5000U;
        sf_rec.seq12 = (uint16_t)(300U + i);
        sf_rec.age4 = 0U;
        (void)agg_arbiter_on_rx_batch(&w->sink.agg, &sf_rec, 1U);
    }
    for (i = 0U; i < 48U; i++)
    {
        proto_record_t q_rec;

        q_rec.area_id = (uint16_t)(1U + (i % 10U));
        q_rec.sensor_id = (uint16_t)(1400U + i);
        q_rec.temp_centi_c = 2500;
        q_rec.hum_centi_pct = 5100U;
        q_rec.seq12 = (uint16_t)(400U + i);
        q_rec.age4 = 0U;
        sim_ledger_record_sent(&w->sink,
                               q_rec.area_id,
                               q_rec.sensor_id,
                               q_rec.seq12,
                               sf);
        CHECK(agg_arbiter_on_rx_batch(&w->relays[11].agg, &q_rec, 1U) !=
              PROTO_FLOW_BUSY_HOLD);
    }

    /* Inject all 9 local slots on R_11 and R_12 at t=0. */
    for (s = 0U; s < PROTO_MAX_SENSORS_PER_AREA; s++)
    {
        CHECK(sim_inject_s_data(w,
                                11U,
                                (uint16_t)(800U + s),
                                s,
                                (int16_t)(2500 + s * 10),
                                5300U,
                                true));
        CHECK(sim_inject_s_data(w,
                                12U,
                                (uint16_t)(850U + s),
                                s,
                                (int16_t)(2550 + s * 10),
                                5350U,
                                true));
    }

    /*
     * Drain 8 recs (1 batch) from Sink at t=0, t=31, and t=61 so R_12
     * experiences RED BUSY_HOLD across all 3 tiers: 6:2 (<30 s), 4:4 (31 s),
     * and 0:8 (>=60 s pure local preemption), then open drain at t>=62.
     */
    for (t = 0U; t < 80U; t++)
    {
        uint32_t cur_sf = sf++;
        uint8_t a;

        sim_step_phase0(w, cur_sf);

        if (t == 0U || t == 31U || t == 61U)
        {
            uint8_t d;

            for (d = 0U; d < 1U; d++)
            {
                proto_agg_data_t out_f;
                proto_chain_ack_t ack;
                uint8_t ret_loc = 0U;

                if (!agg_arbiter_prepare_tx(&w->sink.agg,
                                            NULL,
                                            0U,
                                            1U,
                                            false,
                                            false,
                                            false,
                                            &out_f))
                {
                    break;
                }
                ack.flow_ctrl = PROTO_FLOW_OK;
                ack.is_bypass_ack = false;
                ack.echo_batch_seq = out_f.batch_seq;
                ack.sched_ver = 1U;
                ack.sync_level = 0U;
                ack.phase_err_ticks = 0;
                (void)agg_arbiter_on_chain_ack(&w->sink.agg,
                                               NULL,
                                               &ack,
                                               &ret_loc);
            }
            w->sink.throttle_enabled = true;
            w->sink.throttle_budget_per_sf = 0U;
        }
        else if (t >= 62U)
        {
            w->sink.throttle_enabled = false;
        }
        else
        {
            w->sink.throttle_enabled = true;
            w->sink.throttle_budget_per_sf = 0U;
        }

        /* At t=35, re-inject retired (!pending) R_12 slots for next cycle. */
        if (t == 35U)
        {
            for (s = 0U; s < PROTO_MAX_SENSORS_PER_AREA; s++)
            {
                if (!w->relays[11].intra.slots[s].pending)
                {
                    CHECK(sim_inject_s_data(w,
                                            12U,
                                            (uint16_t)(850U + s),
                                            s,
                                            (int16_t)(2600 + s * 10),
                                            5400U,
                                            true));
                    w->r12_reinjected_cnt++;
                }
            }
        }

        /* Keep upstream feeding Q_fwd under congestion. */
        if (t < 60U && (t % 10U) == 0U)
        {
            for (a = 1U; a <= 10U; a++)
            {
                (void)sim_inject_s_data(w,
                                        a,
                                        (uint16_t)(700U + a),
                                        (uint8_t)(t % 9U),
                                        2600,
                                        5200U,
                                        true);
            }
        }

        sim_step_phase2_wpipe(w, cur_sf);
        sim_step_phase3_wbyp(w, cur_sf);
    }

    for (i = 0U; i < SIM_HOP_COUNT; i++)
    {
        total_bypass_enters += w->relays[i].bypass.bypass_enter_count;
    }
    local_total = w->local_track_used;
    for (t = 0U; t < local_total; t++)
    {
        if (!w->local_track[t].exited)
        {
            local_pending_left++;
        }
        if (sim_find_sent(&w->sink,
                          w->local_track[t].area_id,
                          w->local_track[t].sensor_id,
                          w->local_track[t].seq12) >= 0)
        {
            uint32_t j;
            bool found = false;

            for (j = 0U; j < w->sink.deliv_used; j++)
            {
                if (w->sink.deliv[j].valid &&
                    w->sink.deliv[j].area_id == w->local_track[t].area_id &&
                    w->sink.deliv[j].sensor_id == w->local_track[t].sensor_id &&
                    w->sink.deliv[j].seq12 == w->local_track[t].seq12)
                {
                    found = true;
                    break;
                }
            }
            if (!found)
            {
                local_missing_sink++;
            }
        }
    }

    CHECK(w->sink.red_busy_hold_count > 0U);
    CHECK(total_bypass_enters == 0U);
    CHECK(w->local_slot_mask_r11 == PROTO_OCCUPIED_MASK_ALL);
    CHECK(w->local_slot_mask_r12 == PROTO_OCCUPIED_MASK_ALL);
    CHECK(local_total == (18U + w->r12_reinjected_cnt));
    CHECK(local_pending_left == 0U);
    CHECK(local_missing_sink == 0U);
    CHECK(w->local_max_exit_sec_r11 <= 65U);
    CHECK(w->local_max_exit_sec_r12 <= 65U);
    CHECK(w->saw_tier_low && w->saw_tier_med && w->saw_tier_high);
    CHECK(w->tier_high_pure_local);
    CHECK(w->sink.dup_delivered_count == 0U);

    printf("  red_busy_hold=%lu, bypass_enters=%lu, red_dup_m0_ok=%u\n",
           (unsigned long)w->sink.red_busy_hold_count,
           (unsigned long)total_bypass_enters,
           (unsigned)tested_red_dup_m0);
    printf("  tiers low/med/high=%u/%u/%u pure_local_0_8=%u\n",
           (unsigned)w->saw_tier_low,
           (unsigned)w->saw_tier_med,
           (unsigned)w->saw_tier_high,
           (unsigned)w->tier_high_pure_local);
    printf("  R11 mask=0x%03X max_exit=%lu s, "
           "R12 mask=0x%03X max_exit=%lu s, miss=%lu, dup=%lu\n",
           (unsigned)w->local_slot_mask_r11,
           (unsigned long)w->local_max_exit_sec_r11,
           (unsigned)w->local_slot_mask_r12,
           (unsigned long)w->local_max_exit_sec_r12,
           (unsigned long)local_missing_sink,
           (unsigned long)w->sink.dup_delivered_count);
}

/* ===== Scenario 5: Online 12-Node Two-Phase Cutover (M=6 -> M=4) ========== */
static void test_scenario_5_two_phase_cutover(void)
{
    sim_world_t *w = &g_world;
    sched_cutover_ctrl_t coord;
    sched_table_t coord_tbl1;
    sched_table_t coord_tbl2;
    sched_table_t node_tbl2[SIM_HOP_COUNT];
    uint32_t sf = 0U;
    uint32_t act_sf;
    uint32_t t;
    uint8_t i;
    uint8_t min_dist = 0U;
    uint8_t ver = 0U;
    bool ok;

    printf("\n--- Scenario 5: Online Two-Phase Cutover (M=6 -> M=4) ---\n");
    CHECK(sched_verify_isolation(4U, SIM_HOP_COUNT, &min_dist));

    sim_world_init(w, SCHED_M_DEFAULT, 1U, 500U);
    sim_run_cold_sync(w, &sf);
    CHECK(sim_all_relays_locked(w));

    /* Initialize Sink quorum coordinator for ver=1, M=6. */
    CHECK(sched_build_node_table(1U,
                                 6U,
                                 0U,
                                 false,
                                 SIM_SINK_ID,
                                 0U,
                                 false,
                                 &coord_tbl1));
    CHECK(sched_build_node_table(2U,
                                 4U,
                                 0U,
                                 false,
                                 SIM_SINK_ID,
                                 0U,
                                 false,
                                 &coord_tbl2));
    CHECK(sched_ctrl_init(&coord,
                          SIM_SINK_ID,
                          SIM_WEAK_RSSI_THR,
                          SIM_STRONG_RSSI_THR,
                          &coord_tbl1,
                          500U));

    act_sf = sf + 30U;

    /* Phase 1: Stage ver=2, M=4 on coordinator and all 12 relays. */
    ok = sched_ctrl_stage_backup(&coord,
                                 &coord_tbl2,
                                 sf,
                                 act_sf,
                                 act_sf + 500U,
                                 0x0FFFU);
    CHECK(ok);

    for (i = 0U; i < SIM_HOP_COUNT; i++)
    {
        bool has_rx = (i > 0U);
        bool has_byp = (i + 1U < SIM_HOP_COUNT);
        uint16_t prim = (uint16_t)(i + 2U);
        uint16_t byp = has_byp ? (uint16_t)(i + 3U) : 0U;

        CHECK(sched_build_node_table(2U,
                                     4U,
                                     i,
                                     has_rx,
                                     prim,
                                     byp,
                                     has_byp,
                                     &node_tbl2[i]));
        ok = sched_ctrl_stage_follower_backup(&w->relays[i].sched,
                                              &node_tbl2[i],
                                              sf,
                                              act_sf,
                                              act_sf + 500U);
        CHECK(ok);
    }

    /* Run until act_sf + 40; R_2..R_12 commit, R_1 misses Phase 2. */
    for (t = 0U; t < 70U; t++)
    {
        uint32_t cur_sf = sf++;
        uint8_t a;

        if (cur_sf == (act_sf - 18U))
        {
            bool quorum = false;

            for (i = 0U; i < SIM_HOP_COUNT; i++)
            {
                quorum = sched_ctrl_on_sched_ready(&coord, i, 2U, cur_sf);
            }
            CHECK(quorum);
        }

        if (cur_sf == (act_sf - 8U))
        {
            /* 11 healthy relays (R_2..R_12) receive Phase 2 commit. */
            for (i = 1U; i < SIM_HOP_COUNT; i++)
            {
                CHECK(sched_ctrl_commit_backup(&w->relays[i].sched,
                                               2U,
                                               cur_sf));
            }
            /* R_1 (idx 0) is partitioned and intentionally misses commit. */
        }

        if (sched_ctrl_step_sf(&coord, cur_sf))
        {
            w->sink.sched_ver = coord.active.sched_ver;
        }
        sim_step_phase0(w, cur_sf);

        /* Inject data on healthy R_2..R_12 (and R_1 before act_sf). */
        if ((cur_sf % 5U) == 0U)
        {
            if (cur_sf < act_sf)
            {
                (void)sim_inject_s_data(w, 1U, 1001U, 0U, 2500, 5000U, true);
            }
            for (a = 2U; a <= SIM_HOP_COUNT; a++)
            {
                (void)sim_inject_s_data(w,
                                        a,
                                        (uint16_t)(1000U + a),
                                        0U,
                                        2500,
                                        5000U,
                                        true);
            }
        }

        sim_step_phase2_wpipe(w, cur_sf);
        sim_step_phase3_wbyp(w, cur_sf);

        if (cur_sf == act_sf)
        {
            CHECK(coord.active.sched_ver == 2U);
            CHECK(coord.active.reuse_m == 4U);
            for (i = 1U; i < SIM_HOP_COUNT; i++)
            {
                CHECK(w->relays[i].sched.active.sched_ver == 2U);
                CHECK(w->relays[i].sched.active.reuse_m == 4U);
                CHECK(sched_ctrl_tx_permitted(&w->relays[i].sched,
                                              cur_sf,
                                              &ver));
                CHECK(ver == 2U);
            }
            /* Partitioned straggler R_1 rolled back and is hard-muted. */
            CHECK(w->relays[0].sched.active.sched_ver == 1U);
            CHECK(w->relays[0].sched.cutover_abort_count == 1U);
            CHECK(!sched_ctrl_tx_permitted(&w->relays[0].sched, cur_sf, NULL));
        }
    }

    /* Re-sync partitioned R_1 onto ver=2, M=4 with fresh lease. */
    {
        uint32_t rejoin_start = sf;
        uint32_t rejoin_act = sf + 16U;

        CHECK(sched_ctrl_stage_follower_backup(&w->relays[0].sched,
                                               &node_tbl2[0],
                                               sf,
                                               rejoin_act,
                                               rejoin_act + 500U));

        for (t = 0U; t < 25U; t++)
        {
            uint32_t cur_sf = sf++;

            if (cur_sf == (rejoin_start + 2U))
            {
                CHECK(sched_ctrl_commit_backup(&w->relays[0].sched,
                                               2U,
                                               cur_sf));
            }
            sim_step_phase0(w, cur_sf);
            if (cur_sf == rejoin_act + 1U)
            {
                CHECK(w->relays[0].sched.active.sched_ver == 2U);
                CHECK(w->relays[0].sched.active.reuse_m == 4U);
                CHECK(sched_ctrl_tx_permitted(&w->relays[0].sched,
                                              cur_sf,
                                              &ver));
                CHECK(ver == 2U);
                CHECK(sim_inject_s_data(w, 1U, 1001U, 0U, 2520, 5010U, true));
            }
            sim_step_phase2_wpipe(w, cur_sf);
            sim_step_phase3_wbyp(w, cur_sf);
        }
    }

    CHECK(w->sink.dual_version_tx_count == 0U);
    CHECK(w->sink.cochannel_collision_count == 0U);
    CHECK(w->sink.sent_count > 0U);
    CHECK(w->sink.delivered_count == w->sink.sent_count);
    CHECK(w->sink.dup_delivered_count == 0U);

    printf("  dual_ver_tx=%lu, collisions=%lu, sent=%lu, deliv=%lu, dup=%lu\n",
           (unsigned long)w->sink.dual_version_tx_count,
           (unsigned long)w->sink.cochannel_collision_count,
           (unsigned long)w->sink.sent_count,
           (unsigned long)w->sink.delivered_count,
           (unsigned long)w->sink.dup_delivered_count);
    printf("  R1 aborted=%u, rejoined ver=%u M=%u\n",
           (unsigned)w->relays[0].sched.cutover_abort_count,
           (unsigned)w->relays[0].sched.active.sched_ver,
           (unsigned)w->relays[0].sched.active.reuse_m);
}

int main(void)
{
    unsigned long sz_intra = (unsigned long)sizeof(intra_area_mgr_t);
    unsigned long sz_agg = (unsigned long)sizeof(agg_queue_arbiter_t);
    unsigned long sz_sync = (unsigned long)sizeof(sync_rat_rtc_t);
    unsigned long sz_bypass = (unsigned long)sizeof(bypass_dedup_fsm_t);
    unsigned long sz_sched = (unsigned long)sizeof(sched_cutover_ctrl_t);
    unsigned long sz_total = sz_intra + sz_agg + sz_sync + sz_bypass + sz_sched;

    printf("=== CTM V3.0 12-Hop Chain Simulator (Phase D Step 14) ===\n");
    printf("SRAM sizeof: intra=%lu agg=%lu sync=%lu bypass=%lu sched=%lu "
           "TOTAL=%lu B (limit=%lu B)\n",
           sz_intra,
           sz_agg,
           sz_sync,
           sz_bypass,
           sz_sched,
           sz_total,
           SIM_SRAM_COMBINED_LIMIT);
    CHECK(sz_total <= SIM_SRAM_COMBINED_LIMIT);

    test_scenario_1_normal_12hop();
    test_scenario_2_power_off_s1();
    test_scenario_3_half_dead_lrm_switchback();
    test_scenario_4_congestion_red_zone();
    test_scenario_5_two_phase_cutover();

    if (g_failures != 0U)
    {
        printf("\nchain_sim_test: FAIL (%lu failure(s))\n",
               (unsigned long)g_failures);
        return 1;
    }

    printf("\nchain_sim_test: ALL 5 SCENARIOS PASSED\n");
    return 0;
}
