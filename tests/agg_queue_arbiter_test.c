#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "agg_queue_arbiter.h"

static proto_record_t make_rec(uint16_t area_id,
                               uint16_t sensor_id,
                               uint16_t seq12,
                               uint8_t age4)
{
    proto_record_t r;

    r.area_id = area_id;
    r.sensor_id = sensor_id;
    r.temp_centi_c = (int16_t)(2500 + (int16_t)(seq12 % 100U));
    r.hum_centi_pct = (uint16_t)(5000U + (sensor_id % 50U));
    r.seq12 = seq12;
    r.age4 = age4;
    return r;
}

static void local_join_and_report(intra_area_mgr_t *mgr,
                                  uint16_t sensor_id,
                                  uint16_t seq12,
                                  uint8_t age4,
                                  uint8_t *out_slot_id)
{
    uint8_t slot_id;
    proto_join_req_t req;
    proto_join_rsp_t rsp;
    proto_s_data_t data;
    proto_s_ack_t ack;

    slot_id = intra_area_mgr_find_slot(mgr, sensor_id);
    if (slot_id == INTRA_AREA_INVALID_SLOT)
    {
        req.is_rejoin = false;
        req.target_area_id = mgr->area_id;
        req.sensor_id = sensor_id;
        assert(intra_area_mgr_on_join_req(mgr, &req, 0, &rsp));
        assert(rsp.accepted);
        slot_id = rsp.slot_id;
    }

    data.slot_id = slot_id;
    data.is_l2_retry = false;
    data.record = make_rec(mgr->area_id, sensor_id, seq12, age4);
    assert(intra_area_mgr_on_s_data(mgr, &data, 0, &ack));
    assert(!ack.rejoin_req);

    if (out_slot_id != NULL)
    {
        *out_slot_id = slot_id;
    }
}

static void fill_qfwd(agg_queue_arbiter_t *arb,
                      uint8_t count,
                      uint16_t area_id,
                      uint16_t seq_base,
                      uint8_t age4)
{
    uint8_t done = 0U;

    while (done < count)
    {
        proto_record_t batch[8];
        uint8_t chunk = (uint8_t)(count - done);
        uint8_t i;
        proto_flow_ctrl_t fc;

        if (chunk > 8U)
        {
            chunk = 8U;
        }
        for (i = 0U; i < chunk; i++)
        {
            batch[i] = make_rec(area_id,
                                (uint16_t)(100U + done + i),
                                (uint16_t)(seq_base + done + i),
                                age4);
        }
        fc = agg_arbiter_on_rx_batch(arb, batch, chunk);
        assert((fc == PROTO_FLOW_OK) || (fc == PROTO_FLOW_WARN_PACE));
        done = (uint8_t)(done + chunk);
    }
}

static uint8_t count_area(const proto_agg_data_t *frame, uint16_t area_id)
{
    uint8_t i;
    uint8_t n = 0U;

    for (i = 0U; i < frame->record_count; i++)
    {
        if (frame->records[i].area_id == area_id)
        {
            n++;
        }
    }
    return n;
}

static void test_sizes_and_null_guards(void)
{
    agg_queue_arbiter_t arb;
    proto_agg_data_t frame;
    proto_chain_ack_t ack;
    proto_record_t bad_rec;
    uint8_t retired = 99U;

    printf("sizeof(agg_fwd_entry_t)=%u\n", (unsigned int)sizeof(agg_fwd_entry_t));
    printf("sizeof(agg_inflight_item_t)=%u\n",
           (unsigned int)sizeof(agg_inflight_item_t));
    printf("sizeof(agg_queue_arbiter_t)=%u\n",
           (unsigned int)sizeof(agg_queue_arbiter_t));

    assert(sizeof(agg_fwd_entry_t) == 12U);
    assert(sizeof(agg_inflight_item_t) == 16U);
    assert(sizeof(agg_queue_arbiter_t) <= AGG_SRAM_BUDGET_BYTES);

    assert(!agg_arbiter_init(NULL, 10U));
    assert(agg_arbiter_qfwd_count(NULL) == 0U);
    assert(agg_arbiter_qfwd_free(NULL) == 0U);
    assert(agg_arbiter_flow_zone(NULL) == PROTO_FLOW_BUSY_HOLD);
    assert(!agg_arbiter_has_inflight(NULL));
    assert(agg_arbiter_inflight_count(NULL) == 0U);
    assert(agg_arbiter_backoff_rem_sf(NULL) == 0U);
    assert(agg_arbiter_on_rx_batch(NULL, NULL, 0U) == PROTO_FLOW_BUSY_HOLD);
    assert(!agg_arbiter_prepare_tx(NULL, NULL, 1U, 0U, false, false, true,
                                   &frame));
    memset(&ack, 0, sizeof(ack));
    assert(!agg_arbiter_on_chain_ack(NULL, NULL, &ack, &retired));
    assert(retired == 0U);
    assert(agg_arbiter_tick(NULL, 1U) == 0U);

    assert(agg_arbiter_init(&arb, 20U));
    assert(agg_arbiter_qfwd_count(&arb) == 0U);
    assert(agg_arbiter_qfwd_free(&arb) == AGG_QFWD_CAPACITY);
    assert(agg_arbiter_flow_zone(&arb) == PROTO_FLOW_OK);
    assert(!agg_arbiter_has_inflight(&arb));
    assert(agg_arbiter_inflight_count(&arb) == 0U);
    assert(agg_arbiter_backoff_rem_sf(&arb) == 0U);

    assert(agg_arbiter_on_rx_batch(&arb, NULL, 3U) == PROTO_FLOW_BUSY_HOLD);
    bad_rec = make_rec(10U, 1U, (uint16_t)(PROTO_SEQ12_MAX + 1U), 0U);
    assert(agg_arbiter_on_rx_batch(&arb, &bad_rec, 1U) == PROTO_FLOW_BUSY_HOLD);
    assert(agg_arbiter_qfwd_count(&arb) == 0U);

    assert(!agg_arbiter_prepare_tx(&arb, NULL, 1U, 0U, false, false, true,
                                   NULL));
    assert(!agg_arbiter_prepare_tx(&arb, NULL, 1U,
                                   (uint8_t)(PROTO_SCHED_VER_MAX + 1U),
                                   false, false, true, &frame));

    memset(&ack, 0, sizeof(ack));
    assert(!agg_arbiter_on_chain_ack(&arb, NULL, NULL, &retired));
    assert(!agg_arbiter_on_chain_ack(&arb, NULL, &ack, &retired));
}

static void test_mixing_quotas_and_work_conserving(void)
{
    agg_queue_arbiter_t arb;
    intra_area_mgr_t mgr;
    proto_agg_data_t frame;
    proto_chain_ack_t ack;
    uint8_t i;
    uint8_t retired = 0U;

    /* 1) max_wait < 30 s -> 6:2 */
    assert(agg_arbiter_init(&arb, 20U));
    assert(intra_area_mgr_init(&mgr, 20U));
    fill_qfwd(&arb, 10U, 10U, 1U, 0U);
    for (i = 0U; i < 6U; i++)
    {
        local_join_and_report(&mgr, (uint16_t)(200U + i), (uint16_t)(1U + i),
                              0U, NULL);
    }
    assert(agg_arbiter_prepare_tx(&arb, &mgr, 30U, 5U, false, false, true,
                                  &frame));
    assert(frame.record_count == 8U);
    assert(count_area(&frame, 10U) == 6U);
    assert(count_area(&frame, 20U) == 2U);
    assert(frame.hop_src == 20U);
    assert(frame.hop_dst == 30U);
    assert(frame.sched_ver == 5U);
    ack.flow_ctrl = PROTO_FLOW_OK;
    ack.is_bypass_ack = false;
    ack.echo_batch_seq = frame.batch_seq;
    ack.sched_ver = 5U;
    ack.sync_level = 1U;
    ack.phase_err_ticks = 0;
    assert(agg_arbiter_on_chain_ack(&arb, &mgr, &ack, &retired));
    assert(retired == 2U);

    /* 2) max_wait 30..59 s -> 4:4 and pick oldest 4 local slots */
    assert(agg_arbiter_init(&arb, 20U));
    assert(intra_area_mgr_init(&mgr, 20U));
    fill_qfwd(&arb, 10U, 10U, 50U, 0U);
    for (i = 0U; i < 4U; i++)
    {
        local_join_and_report(&mgr, (uint16_t)(210U + i), (uint16_t)(10U + i),
                              0U, NULL);
    }
    assert(intra_area_mgr_tick(&mgr, 35U) == 0U);
    for (i = 4U; i < 8U; i++)
    {
        local_join_and_report(&mgr, (uint16_t)(210U + i), (uint16_t)(10U + i),
                              0U, NULL);
    }
    assert(intra_area_mgr_max_wait_age_sec(&mgr) == 35U);
    assert(agg_arbiter_prepare_tx(&arb, &mgr, 30U, 5U, false, false, true,
                                  &frame));
    assert(frame.record_count == 8U);
    assert(count_area(&frame, 10U) == 4U);
    assert(count_area(&frame, 20U) == 4U);
    for (i = 0U; i < frame.record_count; i++)
    {
        if (frame.records[i].area_id == 20U)
        {
            assert((frame.records[i].sensor_id >= 210U) &&
                   (frame.records[i].sensor_id <= 213U));
        }
    }

    /* 3) max_wait >= 60 s -> 0:8 full local preemption */
    assert(agg_arbiter_init(&arb, 20U));
    assert(intra_area_mgr_init(&mgr, 20U));
    fill_qfwd(&arb, 10U, 10U, 80U, 0U);
    for (i = 0U; i < 9U; i++)
    {
        local_join_and_report(&mgr, (uint16_t)(220U + i), (uint16_t)(20U + i),
                              0U, NULL);
    }
    assert(intra_area_mgr_tick(&mgr, 60U) == 0U);
    assert(agg_arbiter_prepare_tx(&arb, &mgr, 30U, 1U, false, false, true,
                                  &frame));
    assert(frame.record_count == 8U);
    assert(count_area(&frame, 10U) == 0U);
    assert(count_area(&frame, 20U) == 8U);

    /* 4) Work-conserving: pure Q_fwd fills 8 */
    assert(agg_arbiter_init(&arb, 20U));
    assert(intra_area_mgr_init(&mgr, 20U));
    fill_qfwd(&arb, 9U, 10U, 100U, 0U);
    assert(agg_arbiter_prepare_tx(&arb, &mgr, 30U, 1U, false, false, true,
                                  &frame));
    assert(frame.record_count == 8U);
    assert(count_area(&frame, 10U) == 8U);
    assert(agg_arbiter_qfwd_count(&arb) == 1U);

    /* 5) Work-conserving: pure LSlot fills 8 */
    assert(agg_arbiter_init(&arb, 20U));
    assert(intra_area_mgr_init(&mgr, 20U));
    for (i = 0U; i < 9U; i++)
    {
        local_join_and_report(&mgr, (uint16_t)(230U + i), (uint16_t)(30U + i),
                              0U, NULL);
    }
    assert(agg_arbiter_prepare_tx(&arb, &mgr, 30U, 1U, false, false, true,
                                  &frame));
    assert(frame.record_count == 8U);
    assert(count_area(&frame, 20U) == 8U);

    /* 6) Work-conserving: single record sends immediately */
    assert(agg_arbiter_init(&arb, 20U));
    assert(intra_area_mgr_init(&mgr, 20U));
    local_join_and_report(&mgr, 240U, 1U, 0U, NULL);
    assert(agg_arbiter_prepare_tx(&arb, &mgr, 30U, 1U, false, false, true,
                                  &frame));
    assert(frame.record_count == 1U);
    assert(frame.records[0].area_id == 20U);

    /* 7) Urgent local 3 + 5 Q_fwd backfill under max_wait >= 60 s */
    assert(agg_arbiter_init(&arb, 20U));
    assert(intra_area_mgr_init(&mgr, 20U));
    fill_qfwd(&arb, 10U, 10U, 200U, 0U);
    for (i = 0U; i < 3U; i++)
    {
        local_join_and_report(&mgr, (uint16_t)(250U + i), (uint16_t)(40U + i),
                              0U, NULL);
    }
    assert(intra_area_mgr_tick(&mgr, 60U) == 0U);
    assert(agg_arbiter_prepare_tx(&arb, &mgr, 30U, 1U, false, false, true,
                                  &frame));
    assert(frame.record_count == 8U);
    assert(count_area(&frame, 20U) == 3U);
    assert(count_area(&frame, 10U) == 5U);

    /* 8) Direct LRM quotas: 3:1 (<30), 2:2 (30..59), 0:4 (>=60) */
    assert(agg_arbiter_init(&arb, 20U));
    assert(intra_area_mgr_init(&mgr, 20U));
    fill_qfwd(&arb, 5U, 10U, 300U, 0U);
    for (i = 0U; i < 5U; i++)
    {
        local_join_and_report(&mgr, (uint16_t)(260U + i), (uint16_t)(50U + i),
                              0U, NULL);
    }
    assert(agg_arbiter_prepare_tx(&arb, &mgr, 30U, 1U, true, true, true,
                                  &frame));
    assert(frame.is_lrm && frame.is_bypass);
    assert(frame.record_count == 4U);
    assert(count_area(&frame, 10U) == 3U);
    assert(count_area(&frame, 20U) == 1U);

    assert(agg_arbiter_init(&arb, 20U));
    assert(intra_area_mgr_tick(&mgr, 30U) == 0U);
    fill_qfwd(&arb, 5U, 10U, 320U, 0U);
    assert(agg_arbiter_prepare_tx(&arb, &mgr, 30U, 1U, true, true, true,
                                  &frame));
    assert(frame.record_count == 4U);
    assert(count_area(&frame, 10U) == 2U);
    assert(count_area(&frame, 20U) == 2U);

    assert(agg_arbiter_init(&arb, 20U));
    assert(intra_area_mgr_tick(&mgr, 30U) == 0U);
    fill_qfwd(&arb, 5U, 10U, 340U, 0U);
    assert(agg_arbiter_prepare_tx(&arb, &mgr, 30U, 1U, true, true, true,
                                  &frame));
    assert(frame.record_count == 4U);
    assert(count_area(&frame, 10U) == 0U);
    assert(count_area(&frame, 20U) == 4U);
}

static void test_three_state_flow_control_and_m0_deadlock_guard(void)
{
    agg_queue_arbiter_t arb;
    proto_record_t batch[8];
    uint8_t i;
    proto_flow_ctrl_t fc;

    assert(agg_arbiter_init(&arb, 20U));
    for (i = 0U; i < 8U; i++)
    {
        batch[i] = make_rec(10U, (uint16_t)(1U + i), (uint16_t)(1U + i), 0U);
    }

    /* Fill to occ = 39 (all green OK) */
    fill_qfwd(&arb, 39U, 10U, 1U, 0U);
    assert(agg_arbiter_qfwd_count(&arb) == 39U);
    assert(agg_arbiter_flow_zone(&arb) == PROTO_FLOW_OK);
    fc = agg_arbiter_on_rx_batch(&arb, batch, 1U);
    assert(fc == PROTO_FLOW_OK);
    assert(agg_arbiter_qfwd_count(&arb) == 40U);
    assert(agg_arbiter_flow_zone(&arb) == PROTO_FLOW_WARN_PACE);

    /* Fill to occ = 52 (yellow WARN_PACE), receive m=8 -> success, occ=60 */
    fill_qfwd(&arb, 12U, 10U, 100U, 0U);
    assert(agg_arbiter_qfwd_count(&arb) == 52U);
    assert(agg_arbiter_flow_zone(&arb) == PROTO_FLOW_WARN_PACE);
    fc = agg_arbiter_on_rx_batch(&arb, batch, 8U);
    assert(fc == PROTO_FLOW_WARN_PACE);
    assert(agg_arbiter_qfwd_count(&arb) == 60U);
    assert(agg_arbiter_flow_zone(&arb) == PROTO_FLOW_BUSY_HOLD);

    /* occ=60 (free=4) receiving m=5 -> atomic reject (0 enqueued) */
    fc = agg_arbiter_on_rx_batch(&arb, batch, 5U);
    assert(fc == PROTO_FLOW_BUSY_HOLD);
    assert(agg_arbiter_qfwd_count(&arb) == 60U);
    assert(arb.rejected_red_count == 1U);

    /* m == 0 anti-deadlock exception in red zone (occ=60) */
    assert(agg_arbiter_on_rx_batch(&arb, NULL, 0U) == PROTO_FLOW_OK);

    /* Exact occ=56 boundary: atomic reject even for m=1 */
    assert(agg_arbiter_init(&arb, 20U));
    fill_qfwd(&arb, 55U, 10U, 200U, 0U);
    assert(agg_arbiter_flow_zone(&arb) == PROTO_FLOW_WARN_PACE);
    fc = agg_arbiter_on_rx_batch(&arb, batch, 1U);
    assert(fc == PROTO_FLOW_WARN_PACE);
    assert(agg_arbiter_qfwd_count(&arb) == 56U);
    assert(agg_arbiter_flow_zone(&arb) == PROTO_FLOW_BUSY_HOLD);
    fc = agg_arbiter_on_rx_batch(&arb, batch, 1U);
    assert(fc == PROTO_FLOW_BUSY_HOLD);
    assert(agg_arbiter_qfwd_count(&arb) == 56U);
    assert(arb.rejected_red_count == 1U);

    /* Test free < eff_m atomicity at occ=55 (free=9) receiving m=10. */
    {
        proto_record_t big_batch[10];

        assert(agg_arbiter_init(&arb, 20U));
        fill_qfwd(&arb, 55U, 10U, 300U, 0U);
        for (i = 0U; i < 10U; i++)
        {
            big_batch[i] = make_rec(10U, (uint16_t)(50U + i),
                                    (uint16_t)(300U + i), 0U);
        }
        fc = agg_arbiter_on_rx_batch(&arb, big_batch, 10U);
        assert(fc == PROTO_FLOW_BUSY_HOLD);
        assert(agg_arbiter_qfwd_count(&arb) == 55U);
        assert(arb.rejected_red_count == 1U);

        /* Fill to occ=64 (full capacity: occ=55 + eff_m=9 -> 64) */
        fc = agg_arbiter_on_rx_batch(&arb, big_batch, 9U);
        assert(fc == PROTO_FLOW_WARN_PACE);
        assert(agg_arbiter_qfwd_count(&arb) == 64U);
        assert(agg_arbiter_qfwd_free(&arb) == 0U);
        assert(agg_arbiter_on_rx_batch(&arb, NULL, 0U) == PROTO_FLOW_OK);
    }

    /* Expired-only batch in red zone returns OK and increments dropped */
    {
        proto_record_t exp_rec = make_rec(10U, 99U, 500U, PROTO_AGE4_MAX);

        assert(agg_arbiter_on_rx_batch(&arb, &exp_rec, 1U) == PROTO_FLOW_OK);
        assert(arb.dropped_expired_count == 1U);
        assert(agg_arbiter_qfwd_count(&arb) == 64U);
    }
}

static void test_yellow_pacing_and_red_backoff(void)
{
    agg_queue_arbiter_t arb;
    intra_area_mgr_t mgr;
    proto_agg_data_t frame1;
    proto_agg_data_t frame2;
    proto_chain_ack_t ack;
    uint8_t retired = 0U;
    uint8_t orig_seq;

    assert(agg_arbiter_init(&arb, 20U));
    assert(intra_area_mgr_init(&mgr, 20U));
    fill_qfwd(&arb, 4U, 10U, 1U, 0U);
    local_join_and_report(&mgr, 201U, 1U, 0U, NULL);

    /* Send first batch, receive WARN_PACE -> next slot skipped */
    assert(agg_arbiter_prepare_tx(&arb, &mgr, 30U, 1U, false, false, true,
                                  &frame1));
    assert(frame1.record_count == 5U);
    ack.flow_ctrl = PROTO_FLOW_WARN_PACE;
    ack.is_bypass_ack = false;
    ack.echo_batch_seq = frame1.batch_seq;
    ack.sched_ver = 1U;
    ack.sync_level = 0U;
    ack.phase_err_ticks = 0;
    assert(agg_arbiter_on_chain_ack(&arb, &mgr, &ack, &retired));
    assert(retired == 1U);

    /* Empty queue does not consume skip flag */
    assert(!agg_arbiter_prepare_tx(&arb, &mgr, 30U, 1U, false, false, true,
                                   &frame2));
    assert(arb.tx_pace_warn && arb.pace_skip_next);

    /* Add new record -> first pacing slot skipped, second sends */
    fill_qfwd(&arb, 2U, 10U, 20U, 0U);
    assert(!agg_arbiter_prepare_tx(&arb, &mgr, 30U, 1U, false, false, true,
                                   &frame2));
    assert(agg_arbiter_prepare_tx(&arb, &mgr, 30U, 1U, false, false, true,
                                  &frame2));
    assert(frame2.record_count == 2U);
    orig_seq = frame2.batch_seq;

    /* Receive BUSY_HOLD -> no retirement, backoff 1 sf, retransmit same seq */
    local_join_and_report(&mgr, 202U, 2U, 0U, NULL);
    ack.flow_ctrl = PROTO_FLOW_BUSY_HOLD;
    ack.echo_batch_seq = orig_seq;
    assert(agg_arbiter_on_chain_ack(&arb, &mgr, &ack, &retired));
    assert(retired == 0U);
    assert(agg_arbiter_has_inflight(&arb));
    assert(agg_arbiter_inflight_count(&arb) == 2U);
    assert(agg_arbiter_backoff_rem_sf(&arb) == AGG_BUSY_HOLD_BACKOFF_SF);
    assert(!agg_arbiter_prepare_tx(&arb, &mgr, 30U, 1U, false, false, true,
                                   &frame2));

    assert(agg_arbiter_tick(&arb, 1U) == 0U);
    assert(agg_arbiter_backoff_rem_sf(&arb) == 0U);
    assert(agg_arbiter_prepare_tx(&arb, &mgr, 30U, 1U, false, false, true,
                                  &frame2));
    assert(frame2.batch_seq == orig_seq);
    assert(frame2.record_count == 2U);

    ack.flow_ctrl = PROTO_FLOW_OK;
    ack.echo_batch_seq = orig_seq;
    assert(agg_arbiter_on_chain_ack(&arb, &mgr, &ack, &retired));
    assert(!agg_arbiter_has_inflight(&arb));
    assert(intra_area_mgr_pending_count(&mgr) == 1U);
}

static void test_lrm_split_and_snapshot_retirement(void)
{
    agg_queue_arbiter_t arb;
    intra_area_mgr_t mgr;
    proto_agg_data_t frame_50k;
    proto_agg_data_t seg1;
    proto_agg_data_t seg2;
    proto_chain_ack_t ack;
    uint8_t wire[PROTO_AGG_MAX_LEN_50K];
    size_t wire_len;
    uint8_t slot_ids[5];
    uint8_t b0;
    uint8_t b1;
    uint8_t b2;
    uint8_t retired = 0U;
    uint8_t i;

    /* Part A: 4 Q_fwd + 3 local = 7, split 4 + 3 with fresh batch_seq */
    assert(agg_arbiter_init(&arb, 20U));
    assert(intra_area_mgr_init(&mgr, 20U));
    fill_qfwd(&arb, 4U, 10U, 1U, 0U);
    for (i = 0U; i < 3U; i++)
    {
        local_join_and_report(&mgr, (uint16_t)(300U + i), (uint16_t)(1U + i),
                              0U, &slot_ids[i]);
    }
    assert(intra_area_mgr_tick(&mgr, 35U) == 0U);
    assert(agg_arbiter_prepare_tx(&arb, &mgr, 30U, 7U, false, false, true,
                                  &frame_50k));
    assert(frame_50k.record_count == 7U);
    b0 = frame_50k.batch_seq;

    assert(agg_arbiter_prepare_tx(&arb, &mgr, 30U, 7U, true, true, true,
                                  &seg1));
    assert(seg1.is_lrm && seg1.is_bypass);
    assert(seg1.record_count == 4U);
    b1 = seg1.batch_seq;
    assert(b1 != b0);
    wire_len = proto_encode_agg_data(&seg1, wire, sizeof(wire));
    assert((wire_len > 0U) && (wire_len <= PROTO_AGG_MAX_LEN_LRM));

    ack.flow_ctrl = PROTO_FLOW_OK;
    ack.is_bypass_ack = true;
    ack.echo_batch_seq = b1;
    ack.sched_ver = 7U;
    ack.sync_level = 1U;
    ack.phase_err_ticks = 0;
    assert(agg_arbiter_on_chain_ack(&arb, &mgr, &ack, &retired));
    assert(retired == 0U);
    assert(intra_area_mgr_pending_count(&mgr) == 3U);

    assert(agg_arbiter_prepare_tx(&arb, &mgr, 30U, 7U, true, true, true,
                                  &seg2));
    assert(seg2.record_count == 3U);
    b2 = seg2.batch_seq;
    assert((b2 != b1) && (b2 != b0));
    wire_len = proto_encode_agg_data(&seg2, wire, sizeof(wire));
    assert((wire_len > 0U) && (wire_len <= PROTO_AGG_MAX_LEN_LRM));

    ack.echo_batch_seq = b2;
    assert(agg_arbiter_on_chain_ack(&arb, &mgr, &ack, &retired));
    assert(retired == 3U);
    assert(intra_area_mgr_pending_count(&mgr) == 0U);
    assert(!agg_arbiter_has_inflight(&arb));

    /* Part B: 2 Q_fwd + 5 local = 7, overwrite 1 local slot in seg1 before ACK */
    assert(agg_arbiter_init(&arb, 20U));
    assert(intra_area_mgr_init(&mgr, 20U));
    fill_qfwd(&arb, 2U, 10U, 50U, 0U);
    for (i = 0U; i < 5U; i++)
    {
        local_join_and_report(&mgr, (uint16_t)(310U + i), (uint16_t)(10U + i),
                              0U, &slot_ids[i]);
    }
    assert(intra_area_mgr_tick(&mgr, 35U) == 0U);
    /* wait_age=35 s -> quota 4:4; backfill fills 2 Q_fwd + 5 local = 7. */
    assert(agg_arbiter_prepare_tx(&arb, &mgr, 30U, 2U, false, false, true,
                                  &frame_50k));
    assert(frame_50k.record_count == 7U);
    assert(count_area(&frame_50k, 10U) == 2U);
    assert(count_area(&frame_50k, 20U) == 5U);
    b0 = frame_50k.batch_seq;

    assert(agg_arbiter_prepare_tx(&arb, &mgr, 30U, 2U, true, true, true,
                                  &seg1));
    assert(seg1.record_count == 4U);
    assert(count_area(&seg1, 10U) == 2U);
    assert(count_area(&seg1, 20U) == 2U);
    b1 = seg1.batch_seq;
    assert(b1 != b0);

    /* Overwrite first local sensor in seg1 (sensor 310 -> new seq12=99) */
    local_join_and_report(&mgr, 310U, 99U, 0U, NULL);

    ack.echo_batch_seq = b1;
    assert(agg_arbiter_on_chain_ack(&arb, &mgr, &ack, &retired));
    /* Only 1 of 2 local slots in seg1 retired; overwritten 310 & seg2 kept! */
    assert(retired == 1U);
    assert(intra_area_mgr_pending_count(&mgr) == 4U);
    assert(mgr.slots[slot_ids[0]].pending);
    assert(mgr.slots[slot_ids[0]].record.seq12 == 99U);
    assert(!mgr.slots[slot_ids[1]].pending);
    assert(mgr.slots[slot_ids[2]].pending);
    assert(mgr.slots[slot_ids[3]].pending);
    assert(mgr.slots[slot_ids[4]].pending);

    /* Wrong seq ACK rejected */
    ack.echo_batch_seq = b1;
    assert(!agg_arbiter_on_chain_ack(&arb, &mgr, &ack, &retired));

    assert(agg_arbiter_prepare_tx(&arb, &mgr, 30U, 2U, true, true, true,
                                  &seg2));
    assert(seg2.record_count == 3U);
    b2 = seg2.batch_seq;
    assert(b2 != b1);
    ack.echo_batch_seq = b2;
    assert(agg_arbiter_on_chain_ack(&arb, &mgr, &ack, &retired));
    assert(retired == 3U);
    assert(intra_area_mgr_pending_count(&mgr) == 1U);
    assert(mgr.slots[slot_ids[0]].pending);
    assert(!agg_arbiter_has_inflight(&arb));
}

static void test_aging_90s_and_inflight_renumbering(void)
{
    agg_queue_arbiter_t arb;
    proto_record_t recs[2];
    proto_agg_data_t frame1;
    proto_agg_data_t frame2;
    uint8_t i;
    uint8_t b1;

    /* 1) q_fwd 1 s tick: 89 s retained with age4=14, 90 s evicted */
    assert(agg_arbiter_init(&arb, 20U));
    recs[0] = make_rec(10U, 1U, 1U, 0U);
    assert(agg_arbiter_on_rx_batch(&arb, recs, 1U) == PROTO_FLOW_OK);
    for (i = 0U; i < 89U; i++)
    {
        assert(agg_arbiter_tick(&arb, 1U) == 0U);
    }
    assert(agg_arbiter_qfwd_count(&arb) == 1U);
    assert(arb.q_fwd[arb.q_head].age4 == 14U);
    assert(agg_arbiter_tick(&arb, 1U) == 1U);
    assert(agg_arbiter_qfwd_count(&arb) == 0U);
    assert(arb.dropped_expired_count == 1U);

    /* 2) UINT32_MAX step overflow guard */
    recs[0] = make_rec(10U, 2U, 2U, 0U);
    assert(agg_arbiter_on_rx_batch(&arb, recs, 1U) == PROTO_FLOW_OK);
    assert(agg_arbiter_tick(&arb, UINT32_MAX) == 1U);
    assert(agg_arbiter_qfwd_count(&arb) == 0U);
    assert(arb.dropped_expired_count == 2U);

    /* 3) Inflight partial expiration forces fresh batch_seq */
    assert(agg_arbiter_init(&arb, 20U));
    recs[0] = make_rec(10U, 10U, 10U, 14U);
    recs[1] = make_rec(10U, 11U, 11U, 0U);
    assert(agg_arbiter_on_rx_batch(&arb, recs, 2U) == PROTO_FLOW_OK);
    assert(agg_arbiter_prepare_tx(&arb, NULL, 30U, 1U, false, false, true,
                                  &frame1));
    assert(frame1.record_count == 2U);
    b1 = frame1.batch_seq;

    assert(agg_arbiter_tick(&arb, 6U) == 1U);
    assert(agg_arbiter_inflight_count(&arb) == 1U);
    assert(agg_arbiter_prepare_tx(&arb, NULL, 30U, 1U, false, false, true,
                                  &frame2));
    assert(frame2.record_count == 1U);
    assert(frame2.records[0].sensor_id == 11U);
    assert(frame2.batch_seq != b1);

    /* 4) Full inflight expiration clears inflight and packs fresh q_fwd */
    assert(agg_arbiter_tick(&arb, 90U) == 1U);
    assert(!agg_arbiter_has_inflight(&arb));
    fill_qfwd(&arb, 1U, 10U, 77U, 0U);
    assert(agg_arbiter_prepare_tx(&arb, NULL, 30U, 1U, false, false, true,
                                  &frame2));
    assert(frame2.record_count == 1U);
    assert(frame2.records[0].seq12 == 77U);
}

static void test_red_pressure_local_9_slot_drain(void)
{
    agg_queue_arbiter_t arb;
    intra_area_mgr_t mgr;
    proto_agg_data_t frame;
    proto_chain_ack_t ack;
    uint8_t i;
    uint8_t round;
    uint8_t total_retired = 0U;
    uint8_t retired = 0U;

    assert(agg_arbiter_init(&arb, 20U));
    assert(intra_area_mgr_init(&mgr, 20U));

    for (i = 0U; i < PROTO_MAX_SENSORS_PER_AREA; i++)
    {
        local_join_and_report(&mgr, (uint16_t)(400U + i), (uint16_t)(1U + i),
                              0U, NULL);
    }

    /* Keep Q_fwd saturated in red zone (56 records) */
    fill_qfwd(&arb, 56U, 10U, 1U, 0U);
    assert(agg_arbiter_flow_zone(&arb) == PROTO_FLOW_BUSY_HOLD);

    /* Age local slots to 60 s -> triggers 0:8 preemption even under pressure */
    assert(intra_area_mgr_tick(&mgr, 60U) == 0U);

    for (round = 0U; (round < 20U) && (total_retired < 9U); round++)
    {
        if (agg_arbiter_qfwd_count(&arb) < 56U)
        {
            fill_qfwd(&arb, (uint8_t)(56U - agg_arbiter_qfwd_count(&arb)),
                      10U, (uint16_t)(200U + round * 10U), 0U);
        }

        if (agg_arbiter_prepare_tx(&arb, &mgr, 30U, 1U, false, false, true,
                                   &frame))
        {
            ack.is_bypass_ack = false;
            ack.echo_batch_seq = frame.batch_seq;
            ack.sched_ver = 1U;
            ack.sync_level = 1U;
            ack.phase_err_ticks = 0;

            /* Intermittent BUSY_HOLD every 3rd round */
            if ((round % 3U) == 1U)
            {
                ack.flow_ctrl = PROTO_FLOW_BUSY_HOLD;
                assert(agg_arbiter_on_chain_ack(&arb, &mgr, &ack, &retired));
                assert(retired == 0U);
            }
            else
            {
                ack.flow_ctrl = PROTO_FLOW_OK;
                assert(agg_arbiter_on_chain_ack(&arb, &mgr, &ack, &retired));
                total_retired = (uint8_t)(total_retired + retired);
            }
        }

        (void)agg_arbiter_tick(&arb, 1U);
        (void)intra_area_mgr_tick(&mgr, 1U);
    }

    assert(total_retired == PROTO_MAX_SENSORS_PER_AREA);
    assert(intra_area_mgr_pending_count(&mgr) == 0U);
}

int main(void)
{
    test_sizes_and_null_guards();
    test_mixing_quotas_and_work_conserving();
    test_three_state_flow_control_and_m0_deadlock_guard();
    test_yellow_pacing_and_red_backoff();
    test_lrm_split_and_snapshot_retirement();
    test_aging_90s_and_inflight_renumbering();
    test_red_pressure_local_9_slot_drain();

    printf("agg_queue_arbiter_test: ALL TESTS PASSED\n");
    return 0;
}
