#include <string.h>

#include "agg_queue_arbiter.h"

static void agg_record_to_entry(const proto_record_t *rec,
                                uint8_t age_rem_sec,
                                agg_fwd_entry_t *entry)
{
    entry->area_id = rec->area_id;
    entry->sensor_id = rec->sensor_id;
    entry->temp_centi_c = rec->temp_centi_c;
    entry->hum_centi_pct = rec->hum_centi_pct;
    entry->seq12 = rec->seq12;
    entry->age4 = rec->age4;
    entry->age_rem_sec = age_rem_sec;
}

static void agg_entry_to_record(const agg_fwd_entry_t *entry,
                                proto_record_t *rec)
{
    rec->area_id = entry->area_id;
    rec->sensor_id = entry->sensor_id;
    rec->temp_centi_c = entry->temp_centi_c;
    rec->hum_centi_pct = entry->hum_centi_pct;
    rec->seq12 = entry->seq12;
    rec->age4 = entry->age4;
}

static bool agg_entry_advance_age(agg_fwd_entry_t *entry, uint32_t delta_sec)
{
    uint32_t total_rem;
    uint32_t steps;
    uint32_t added_age;

    if ((entry->age4 >= PROTO_AGE4_MAX) ||
        (delta_sec >= PROTO_RECORD_MAX_AGE_SEC))
    {
        entry->age4 = PROTO_AGE4_MAX;
        entry->age_rem_sec = 0U;
        return false;
    }

    total_rem = (uint32_t)entry->age_rem_sec + delta_sec;
    steps = total_rem / PROTO_AGE_STEP_SEC;
    entry->age_rem_sec = (uint8_t)(total_rem % PROTO_AGE_STEP_SEC);

    added_age = (uint32_t)entry->age4 + steps;
    if (added_age >= PROTO_AGE4_MAX)
    {
        entry->age4 = PROTO_AGE4_MAX;
        entry->age_rem_sec = 0U;
        return false;
    }

    entry->age4 = (uint8_t)added_age;
    return true;
}

static void agg_build_new_inflight(agg_queue_arbiter_t *arb,
                                   const intra_area_mgr_t *local_mgr,
                                   bool is_lrm,
                                   uint8_t avail_local)
{
    uint8_t max_batch = is_lrm ? PROTO_AGG_MAX_RECORDS_LRM :
                                 PROTO_AGG_MAX_RECORDS_50K;
    uint8_t avail_fwd = arb->q_count;
    uint8_t max_wait = (local_mgr != NULL) ?
                       intra_area_mgr_max_wait_age_sec(local_mgr) : 0U;
    uint8_t quota_fwd;
    uint8_t quota_local;
    uint8_t take_fwd;
    uint8_t take_local;
    uint8_t rem;
    uint8_t picked_local = 0U;
    uint8_t i;

    if (max_wait >= AGG_LOCAL_AGE_HIGH_SEC)
    {
        quota_fwd = 0U;
        quota_local = max_batch;
    }
    else if (max_wait >= AGG_LOCAL_AGE_MED_SEC)
    {
        quota_fwd = is_lrm ? 2U : 4U;
        quota_local = is_lrm ? 2U : 4U;
    }
    else
    {
        quota_fwd = is_lrm ? 3U : 6U;
        quota_local = is_lrm ? 1U : 2U;
    }

    take_fwd = (avail_fwd < quota_fwd) ? avail_fwd : quota_fwd;
    take_local = (avail_local < quota_local) ? avail_local : quota_local;
    rem = (uint8_t)(max_batch - (uint8_t)(take_fwd + take_local));

    if (rem > 0U)
    {
        uint8_t add;

        if (max_wait >= AGG_LOCAL_AGE_HIGH_SEC)
        {
            add = (uint8_t)(avail_local - take_local);
            if (add > rem)
            {
                add = rem;
            }
            take_local = (uint8_t)(take_local + add);
            rem = (uint8_t)(rem - add);

            add = (uint8_t)(avail_fwd - take_fwd);
            if (add > rem)
            {
                add = rem;
            }
            take_fwd = (uint8_t)(take_fwd + add);
        }
        else
        {
            add = (uint8_t)(avail_fwd - take_fwd);
            if (add > rem)
            {
                add = rem;
            }
            take_fwd = (uint8_t)(take_fwd + add);
            rem = (uint8_t)(rem - add);

            add = (uint8_t)(avail_local - take_local);
            if (add > rem)
            {
                add = rem;
            }
            take_local = (uint8_t)(take_local + add);
        }
    }

    for (i = 0U; i < take_fwd; i++)
    {
        agg_inflight_item_t *item = &arb->inflight.items[i];

        item->entry = arb->q_fwd[arb->q_head];
        item->snap_ver = 0U;
        item->slot_id = INTRA_AREA_INVALID_SLOT;
        item->from_local = false;
        arb->q_head = (uint8_t)((arb->q_head + 1U) % AGG_QFWD_CAPACITY);
        arb->q_count--;
    }

    if ((take_local > 0U) && (local_mgr != NULL))
    {
        proto_record_t local_recs[PROTO_AGG_MAX_RECORDS_50K];
        intra_area_snap_t local_snaps[PROTO_AGG_MAX_RECORDS_50K];

        picked_local = intra_area_mgr_pick_pending(local_mgr,
                                                   take_local,
                                                   0U,
                                                   local_recs,
                                                   local_snaps);
        for (i = 0U; i < picked_local; i++)
        {
            agg_inflight_item_t *item = &arb->inflight.items[take_fwd + i];
            uint8_t slot_id = local_snaps[i].slot_id;
            uint8_t age_rem = 0U;

            if (slot_id < PROTO_MAX_SENSORS_PER_AREA)
            {
                age_rem = local_mgr->slots[slot_id].age_rem_sec;
            }

            agg_record_to_entry(&local_recs[i], age_rem, &item->entry);
            item->snap_ver = local_snaps[i].snap_ver;
            item->slot_id = slot_id;
            item->from_local = true;
        }
    }

    arb->inflight.total_count = (uint8_t)(take_fwd + picked_local);
    arb->inflight.tx_count = 0U;
    arb->inflight.batch_seq_valid = false;
    arb->inflight.tx_is_lrm = false;
}

bool agg_arbiter_init(agg_queue_arbiter_t *arb, uint16_t local_area_id)
{
    if (arb == NULL)
    {
        return false;
    }

    memset(arb, 0, sizeof(*arb));
    arb->local_area_id = local_area_id;
    return true;
}

uint8_t agg_arbiter_qfwd_count(const agg_queue_arbiter_t *arb)
{
    if (arb == NULL)
    {
        return 0U;
    }

    return arb->q_count;
}

uint8_t agg_arbiter_qfwd_free(const agg_queue_arbiter_t *arb)
{
    if ((arb == NULL) || (arb->q_count >= AGG_QFWD_CAPACITY))
    {
        return 0U;
    }

    return (uint8_t)(AGG_QFWD_CAPACITY - arb->q_count);
}

proto_flow_ctrl_t agg_arbiter_flow_zone(const agg_queue_arbiter_t *arb)
{
    if (arb == NULL)
    {
        return PROTO_FLOW_BUSY_HOLD;
    }

    if (arb->q_count < AGG_FLOW_YELLOW_THRESHOLD)
    {
        return PROTO_FLOW_OK;
    }

    if (arb->q_count < AGG_FLOW_RED_THRESHOLD)
    {
        return PROTO_FLOW_WARN_PACE;
    }

    return PROTO_FLOW_BUSY_HOLD;
}

bool agg_arbiter_has_inflight(const agg_queue_arbiter_t *arb)
{
    if (arb == NULL)
    {
        return false;
    }

    return (arb->inflight.total_count > 0U);
}

uint8_t agg_arbiter_inflight_count(const agg_queue_arbiter_t *arb)
{
    if (arb == NULL)
    {
        return 0U;
    }

    return arb->inflight.total_count;
}

uint8_t agg_arbiter_backoff_rem_sf(const agg_queue_arbiter_t *arb)
{
    if (arb == NULL)
    {
        return 0U;
    }

    return arb->backoff_sf_rem;
}

proto_flow_ctrl_t agg_arbiter_on_rx_batch(agg_queue_arbiter_t *arb,
                                          const proto_record_t *new_records,
                                          uint8_t m_new_count)
{
    uint8_t i;
    uint8_t eff_m = 0U;
    uint8_t expired_m = 0U;
    uint8_t occ;
    uint8_t free_slots;

    if (arb == NULL)
    {
        return PROTO_FLOW_BUSY_HOLD;
    }

    /* 去重后空批（m == 0）无条件回 OK，防止红区下链路死锁。 */
    if (m_new_count == 0U)
    {
        return PROTO_FLOW_OK;
    }

    if (new_records == NULL)
    {
        return PROTO_FLOW_BUSY_HOLD;
    }

    for (i = 0U; i < m_new_count; i++)
    {
        if (new_records[i].seq12 > PROTO_SEQ12_MAX)
        {
            return PROTO_FLOW_BUSY_HOLD;
        }

        if (new_records[i].age4 >= PROTO_AGE4_MAX)
        {
            expired_m++;
        }
        else
        {
            eff_m++;
        }
    }

    if (eff_m == 0U)
    {
        arb->dropped_expired_count =
            (uint16_t)(arb->dropped_expired_count + (uint16_t)m_new_count);
        return PROTO_FLOW_OK;
    }

    occ = arb->q_count;
    free_slots = (occ < AGG_QFWD_CAPACITY) ?
                 (uint8_t)(AGG_QFWD_CAPACITY - occ) : 0U;
    if ((occ >= AGG_FLOW_RED_THRESHOLD) || (free_slots < eff_m))
    {
        arb->rejected_red_count = (uint16_t)(arb->rejected_red_count + 1U);
        return PROTO_FLOW_BUSY_HOLD;
    }

    for (i = 0U; i < m_new_count; i++)
    {
        if (new_records[i].age4 >= PROTO_AGE4_MAX)
        {
            continue;
        }

        agg_record_to_entry(&new_records[i], 0U, &arb->q_fwd[arb->q_tail]);
        arb->q_tail = (uint8_t)((arb->q_tail + 1U) % AGG_QFWD_CAPACITY);
        arb->q_count++;
    }

    if (expired_m > 0U)
    {
        arb->dropped_expired_count =
            (uint16_t)(arb->dropped_expired_count + (uint16_t)expired_m);
    }

    if (occ < AGG_FLOW_YELLOW_THRESHOLD)
    {
        return PROTO_FLOW_OK;
    }

    return PROTO_FLOW_WARN_PACE;
}

bool agg_arbiter_prepare_tx(agg_queue_arbiter_t *arb,
                            const intra_area_mgr_t *local_mgr,
                            uint16_t hop_dst,
                            uint8_t sched_ver,
                            bool is_bypass,
                            bool is_lrm,
                            bool consume_pacing_slot,
                            proto_agg_data_t *out_frame)
{
    uint8_t avail_local;
    uint8_t desired_count;
    uint8_t i;

    if ((arb == NULL) ||
        (out_frame == NULL) ||
        (sched_ver > PROTO_SCHED_VER_MAX))
    {
        return false;
    }

    if (arb->backoff_sf_rem > 0U)
    {
        return false;
    }

    avail_local = (local_mgr != NULL) ?
                  intra_area_mgr_pending_count(local_mgr) : 0U;
    if ((arb->inflight.total_count == 0U) &&
        (arb->q_count == 0U) &&
        (avail_local == 0U))
    {
        return false;
    }

    if (arb->tx_pace_warn && arb->pace_skip_next && consume_pacing_slot)
    {
        arb->pace_skip_next = false;
        return false;
    }

    if (arb->inflight.total_count == 0U)
    {
        agg_build_new_inflight(arb, local_mgr, is_lrm, avail_local);
        if (arb->inflight.total_count == 0U)
        {
            return false;
        }
    }

    desired_count = is_lrm ?
                    ((arb->inflight.total_count > PROTO_AGG_MAX_RECORDS_LRM) ?
                     PROTO_AGG_MAX_RECORDS_LRM : arb->inflight.total_count) :
                    arb->inflight.total_count;
    if ((!arb->inflight.batch_seq_valid) ||
        (arb->inflight.tx_count != desired_count))
    {
        arb->inflight.batch_seq = arb->next_batch_seq;
        arb->next_batch_seq = (uint8_t)(arb->next_batch_seq + 1U);
        arb->inflight.tx_count = desired_count;
        arb->inflight.batch_seq_valid = true;
    }

    arb->inflight.tx_is_lrm = is_lrm;

    memset(out_frame, 0, sizeof(*out_frame));
    out_frame->is_bypass = is_bypass;
    out_frame->is_lrm = is_lrm;
    out_frame->rate_200k = false;
    out_frame->sched_ver = sched_ver;
    out_frame->hop_dst = hop_dst;
    out_frame->hop_src = arb->local_area_id;
    out_frame->batch_seq = arb->inflight.batch_seq;
    out_frame->record_count = arb->inflight.tx_count;

    for (i = 0U; i < arb->inflight.tx_count; i++)
    {
        agg_entry_to_record(&arb->inflight.items[i].entry,
                            &out_frame->records[i]);
    }

    return true;
}

bool agg_arbiter_on_chain_ack(agg_queue_arbiter_t *arb,
                              intra_area_mgr_t *local_mgr,
                              const proto_chain_ack_t *ack,
                              uint8_t *out_retired_local)
{
    uint8_t retired = 0U;
    uint8_t rem;
    uint8_t i;

    if (out_retired_local != NULL)
    {
        *out_retired_local = 0U;
    }

    if ((arb == NULL) || (ack == NULL))
    {
        return false;
    }

    if (!arb->inflight.batch_seq_valid || (arb->inflight.tx_count == 0U))
    {
        return false;
    }

    if (ack->echo_batch_seq != arb->inflight.batch_seq)
    {
        return false;
    }

    if ((unsigned int)ack->flow_ctrl > (unsigned int)PROTO_FLOW_BUSY_HOLD)
    {
        return false;
    }

    if (ack->flow_ctrl == PROTO_FLOW_BUSY_HOLD)
    {
        arb->backoff_sf_rem = AGG_BUSY_HOLD_BACKOFF_SF;
        arb->tx_pace_warn = false;
        arb->pace_skip_next = false;
        return true;
    }

    /* 仅退役当前已发前导分段内的本地快照，保留 LRM 后续未发分段。 */
    for (i = 0U; i < arb->inflight.tx_count; i++)
    {
        if (arb->inflight.items[i].from_local && (local_mgr != NULL))
        {
            intra_area_snap_t snap;

            snap.slot_id = arb->inflight.items[i].slot_id;
            snap.snap_ver = arb->inflight.items[i].snap_ver;
            if (intra_area_mgr_retire_snapshot(local_mgr, &snap))
            {
                retired++;
            }
        }
    }

    rem = (uint8_t)(arb->inflight.total_count - arb->inflight.tx_count);
    for (i = 0U; i < rem; i++)
    {
        arb->inflight.items[i] =
            arb->inflight.items[arb->inflight.tx_count + i];
    }

    if (rem < arb->inflight.total_count)
    {
        memset(&arb->inflight.items[rem],
               0,
               (size_t)(arb->inflight.total_count - rem) *
               sizeof(arb->inflight.items[0]));
    }

    arb->inflight.total_count = rem;
    arb->inflight.tx_count = 0U;
    arb->inflight.batch_seq_valid = false;
    arb->inflight.tx_is_lrm = false;
    arb->backoff_sf_rem = 0U;

    if (ack->flow_ctrl == PROTO_FLOW_WARN_PACE)
    {
        arb->tx_pace_warn = true;
        arb->pace_skip_next = true;
    }
    else
    {
        arb->tx_pace_warn = false;
        arb->pace_skip_next = false;
    }

    if (out_retired_local != NULL)
    {
        *out_retired_local = retired;
    }

    return true;
}

uint16_t agg_arbiter_tick(agg_queue_arbiter_t *arb, uint32_t delta_sec)
{
    uint16_t dropped = 0U;
    uint8_t old_count;
    uint8_t write_idx;
    uint8_t old_total;
    uint8_t old_tx;
    bool active_expired = false;
    uint8_t i;

    if (arb == NULL)
    {
        return 0U;
    }

    if (arb->backoff_sf_rem > 0U)
    {
        if (delta_sec >= (uint32_t)arb->backoff_sf_rem)
        {
            arb->backoff_sf_rem = 0U;
        }
        else
        {
            arb->backoff_sf_rem = (uint8_t)(arb->backoff_sf_rem -
                                            (uint8_t)delta_sec);
        }
    }

    old_count = arb->q_count;
    write_idx = 0U;
    for (i = 0U; i < old_count; i++)
    {
        uint8_t src_pos = (uint8_t)((arb->q_head + i) % AGG_QFWD_CAPACITY);

        if (agg_entry_advance_age(&arb->q_fwd[src_pos], delta_sec))
        {
            uint8_t dst_pos = (uint8_t)((arb->q_head + write_idx) %
                                        AGG_QFWD_CAPACITY);

            if (dst_pos != src_pos)
            {
                arb->q_fwd[dst_pos] = arb->q_fwd[src_pos];
            }
            write_idx++;
        }
        else
        {
            dropped++;
        }
    }

    arb->q_count = write_idx;
    arb->q_tail = (uint8_t)((arb->q_head + write_idx) % AGG_QFWD_CAPACITY);

    old_total = arb->inflight.total_count;
    old_tx = arb->inflight.tx_count;
    write_idx = 0U;
    for (i = 0U; i < old_total; i++)
    {
        if (agg_entry_advance_age(&arb->inflight.items[i].entry, delta_sec))
        {
            if (write_idx != i)
            {
                arb->inflight.items[write_idx] = arb->inflight.items[i];
            }
            write_idx++;
        }
        else
        {
            if (i < old_tx)
            {
                active_expired = true;
            }
            dropped++;
        }
    }

    if (write_idx < old_total)
    {
        memset(&arb->inflight.items[write_idx],
               0,
               (size_t)(old_total - write_idx) *
               sizeof(arb->inflight.items[0]));
    }

    arb->inflight.total_count = write_idx;
    if (active_expired || (write_idx == 0U))
    {
        /* 活跃在途段载荷已变，强制清除批号以便重发时分配新 batch_seq。 */
        arb->inflight.tx_count = 0U;
        arb->inflight.batch_seq_valid = false;
        arb->inflight.tx_is_lrm = false;
    }

    if (dropped > 0U)
    {
        arb->dropped_expired_count =
            (uint16_t)(arb->dropped_expired_count + dropped);
    }

    return dropped;
}
