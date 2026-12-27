#include <string.h>

#include "intra_area_mgr.h"

static void intra_area_build_ack(uint8_t slot_id,
                                 bool rejoin_req,
                                 uint16_t seq12,
                                 uint8_t assigned_subslot,
                                 int16_t phase_err_ticks,
                                 proto_s_ack_t *out_ack)
{
    out_ack->slot_id = slot_id;
    out_ack->rejoin_req = rejoin_req;
    out_ack->echo_seq_low = (uint8_t)(seq12 & 0xFFU);
    out_ack->assigned_subslot = assigned_subslot;
    out_ack->phase_err_ticks = phase_err_ticks;
}

static void intra_area_build_join_rsp(uint8_t slot_id,
                                      bool accepted,
                                      uint16_t area_id,
                                      uint16_t sensor_id,
                                      uint8_t sf_nom,
                                      uint8_t local_ch,
                                      int16_t phase_err_ticks,
                                      proto_join_rsp_t *out_rsp)
{
    out_rsp->slot_id = slot_id;
    out_rsp->accepted = accepted;
    out_rsp->area_id = area_id;
    out_rsp->sensor_id = sensor_id;
    out_rsp->sf_nom = sf_nom;
    out_rsp->local_ch = local_ch;
    out_rsp->phase_err_ticks = phase_err_ticks;
}

static void intra_area_clear_pending(intra_area_slot_t *slot)
{
    slot->pending = false;
    slot->wait_age_sec = 0U;
    slot->age_rem_sec = 0U;
}

bool intra_area_mgr_init(intra_area_mgr_t *mgr, uint16_t area_id)
{
    if (mgr == NULL)
    {
        return false;
    }

    memset(mgr, 0, sizeof(*mgr));
    mgr->area_id = area_id;
    mgr->local_ch = proto_local_channel(area_id);
    return true;
}

uint16_t intra_area_mgr_occupied_mask(const intra_area_mgr_t *mgr)
{
    if (mgr == NULL)
    {
        return 0U;
    }

    return mgr->occupied_mask;
}

uint8_t intra_area_mgr_active_count(const intra_area_mgr_t *mgr)
{
    if (mgr == NULL)
    {
        return 0U;
    }

    return mgr->active_count;
}

uint8_t intra_area_mgr_pending_count(const intra_area_mgr_t *mgr)
{
    uint8_t i;
    uint8_t count = 0U;

    if (mgr == NULL)
    {
        return 0U;
    }

    for (i = 0U; i < PROTO_MAX_SENSORS_PER_AREA; i++)
    {
        if (mgr->slots[i].occupied && mgr->slots[i].pending)
        {
            count++;
        }
    }

    return count;
}

uint8_t intra_area_mgr_max_wait_age_sec(const intra_area_mgr_t *mgr)
{
    uint8_t i;
    uint8_t max_age = 0U;

    if (mgr == NULL)
    {
        return 0U;
    }

    for (i = 0U; i < PROTO_MAX_SENSORS_PER_AREA; i++)
    {
        if (mgr->slots[i].occupied &&
            mgr->slots[i].pending &&
            (mgr->slots[i].wait_age_sec > max_age))
        {
            max_age = mgr->slots[i].wait_age_sec;
        }
    }

    return max_age;
}

uint8_t intra_area_mgr_find_slot(const intra_area_mgr_t *mgr,
                                 uint16_t sensor_id)
{
    uint8_t i;

    if (mgr == NULL)
    {
        return INTRA_AREA_INVALID_SLOT;
    }

    for (i = 0U; i < PROTO_MAX_SENSORS_PER_AREA; i++)
    {
        if (mgr->slots[i].occupied && (mgr->slots[i].sensor_id == sensor_id))
        {
            return i;
        }
    }

    return INTRA_AREA_INVALID_SLOT;
}

bool intra_area_mgr_evict_slot(intra_area_mgr_t *mgr, uint8_t slot_id)
{
    intra_area_slot_t *slot;

    if ((mgr == NULL) || (slot_id >= PROTO_MAX_SENSORS_PER_AREA))
    {
        return false;
    }

    slot = &mgr->slots[slot_id];
    if (!slot->occupied)
    {
        return false;
    }

    slot->occupied = false;
    slot->has_rx_seq = false;
    intra_area_clear_pending(slot);
    slot->sensor_id = 0U;
    slot->sf_nom = 0U;
    slot->last_rx_seq12 = 0U;
    memset(&slot->record, 0, sizeof(slot->record));
    /* 递增版本号确保历史未退役快照无法误触后续复用该槽位的新节点。 */
    slot->ver = (uint16_t)(slot->ver + 1U);
    mgr->occupied_mask = (uint16_t)(mgr->occupied_mask &
                                    (uint16_t)(~(uint16_t)(1U << slot_id)));
    if (mgr->active_count > 0U)
    {
        mgr->active_count--;
    }

    return true;
}

uint8_t intra_area_mgr_next_free_l2_offset(const intra_area_mgr_t *mgr,
                                           uint16_t sf_idx_epoch)
{
    uint32_t busy_mask = 0UL;
    uint32_t cur_sf;
    uint32_t offset;
    uint8_t slot_id;

    if (mgr == NULL)
    {
        return 1U;
    }

    for (slot_id = 0U; slot_id < PROTO_MAX_SENSORS_PER_AREA; slot_id++)
    {
        uint8_t attempt;

        if (!mgr->slots[slot_id].occupied)
        {
            continue;
        }

        for (attempt = 1U; attempt <= PROTO_L2_MAX_ATTEMPTS; attempt++)
        {
            uint8_t retry_sf = proto_local_l2_retry_sf(mgr->area_id,
                                                       slot_id,
                                                       attempt);

            if ((retry_sf != PROTO_INVALID_SF) &&
                (retry_sf < PROTO_SUPERFRAMES_PER_CYCLE))
            {
                busy_mask |= (1UL << retry_sf);
            }
        }
    }

    cur_sf = (uint32_t)sf_idx_epoch % PROTO_SUPERFRAMES_PER_CYCLE;
    for (offset = 1UL; offset <= PROTO_SUPERFRAMES_PER_CYCLE; offset++)
    {
        uint32_t cand_sf = (cur_sf + offset) % PROTO_SUPERFRAMES_PER_CYCLE;

        if ((busy_mask & (1UL << cand_sf)) == 0UL)
        {
            return (uint8_t)offset;
        }
    }

    return 1U;
}

bool intra_area_mgr_build_bcn(const intra_area_mgr_t *mgr,
                              uint16_t sf_idx_epoch,
                              uint8_t sched_ver,
                              uint16_t rtc_stamp,
                              bool sync_valid,
                              proto_area_bcn_t *out_bcn)
{
    if ((mgr == NULL) ||
        (out_bcn == NULL) ||
        !sync_valid ||
        (sched_ver > PROTO_SCHED_VER_MAX))
    {
        return false;
    }

    out_bcn->join_permit = (mgr->occupied_mask != PROTO_OCCUPIED_MASK_ALL);
    out_bcn->area_id = mgr->area_id;
    out_bcn->sf_idx_epoch = sf_idx_epoch;
    out_bcn->occupied_mask = mgr->occupied_mask;
    out_bcn->sched_ver = sched_ver;
    out_bcn->free_l2_offset =
        intra_area_mgr_next_free_l2_offset(mgr, sf_idx_epoch);
    out_bcn->rtc_stamp = rtc_stamp;
    return true;
}

bool intra_area_mgr_on_join_req(intra_area_mgr_t *mgr,
                                const proto_join_req_t *req,
                                int16_t phase_err_ticks,
                                proto_join_rsp_t *out_rsp)
{
    uint8_t existing_slot;
    uint8_t i;

    if ((mgr == NULL) || (req == NULL) || (out_rsp == NULL))
    {
        return false;
    }

    if (req->target_area_id != mgr->area_id)
    {
        return false;
    }

    existing_slot = intra_area_mgr_find_slot(mgr, req->sensor_id);
    if (existing_slot < PROTO_MAX_SENSORS_PER_AREA)
    {
        intra_area_slot_t *slot = &mgr->slots[existing_slot];

        /* 幂等重入网：允许重启传感器从 seq12=0 上报，且保留未发出样本。 */
        slot->has_rx_seq = false;
        intra_area_build_join_rsp(existing_slot,
                                  true,
                                  mgr->area_id,
                                  req->sensor_id,
                                  slot->sf_nom,
                                  mgr->local_ch,
                                  phase_err_ticks,
                                  out_rsp);
        return true;
    }

    for (i = 0U; i < PROTO_MAX_SENSORS_PER_AREA; i++)
    {
        intra_area_slot_t *slot = &mgr->slots[i];

        if (!slot->occupied)
        {
            slot->occupied = true;
            slot->sensor_id = req->sensor_id;
            slot->sf_nom = proto_local_sf_nom(mgr->area_id, i);
            slot->has_rx_seq = false;
            slot->last_rx_seq12 = 0U;
            intra_area_clear_pending(slot);
            memset(&slot->record, 0, sizeof(slot->record));
            slot->ver = (uint16_t)(slot->ver + 1U);
            mgr->occupied_mask = (uint16_t)(mgr->occupied_mask |
                                            (uint16_t)(1U << i));
            mgr->active_count++;
            intra_area_build_join_rsp(i,
                                      true,
                                      mgr->area_id,
                                      req->sensor_id,
                                      slot->sf_nom,
                                      mgr->local_ch,
                                      phase_err_ticks,
                                      out_rsp);
            return true;
        }
    }

    intra_area_build_join_rsp(0U,
                              false,
                              mgr->area_id,
                              req->sensor_id,
                              0U,
                              mgr->local_ch,
                              phase_err_ticks,
                              out_rsp);
    return true;
}

bool intra_area_mgr_on_s_data(intra_area_mgr_t *mgr,
                              const proto_s_data_t *data,
                              int16_t phase_err_ticks,
                              proto_s_ack_t *out_ack)
{
    intra_area_slot_t *slot;

    if ((mgr == NULL) || (data == NULL) || (out_ack == NULL))
    {
        return false;
    }

    if ((data->slot_id >= PROTO_MAX_SENSORS_PER_AREA) ||
        (data->record.seq12 > PROTO_SEQ12_MAX) ||
        (data->record.age4 > PROTO_AGE4_MAX))
    {
        return false;
    }

    if (data->record.area_id != mgr->area_id)
    {
        return false;
    }

    slot = &mgr->slots[data->slot_id];
    if (!slot->occupied || (slot->sensor_id != data->record.sensor_id))
    {
        intra_area_build_ack(data->slot_id,
                             true,
                             data->record.seq12,
                             0U,
                             phase_err_ticks,
                             out_ack);
        return true;
    }

    if (slot->has_rx_seq && (slot->last_rx_seq12 == data->record.seq12))
    {
        /* L2 重复帧或丢 ACK 重传：保持幂等，不覆写数据也不重置等待计时。 */
        intra_area_build_ack(data->slot_id,
                             false,
                             data->record.seq12,
                             slot->sf_nom,
                             phase_err_ticks,
                             out_ack);
        return true;
    }

    slot->has_rx_seq = true;
    slot->last_rx_seq12 = data->record.seq12;

    if (data->record.age4 >= PROTO_AGE4_MAX)
    {
        /* 已过期入站记录直接淘汰并计数，仍回常规 S_ACK 避免传感器死重试。 */
        intra_area_clear_pending(slot);
        slot->ver = (uint16_t)(slot->ver + 1U);
        mgr->dropped_expired_count =
            (uint16_t)(mgr->dropped_expired_count + 1U);
    }
    else
    {
        slot->record = data->record;
        slot->ver = (uint16_t)(slot->ver + 1U);
        slot->pending = true;
        slot->wait_age_sec = 0U;
        slot->age_rem_sec = 0U;
    }

    intra_area_build_ack(data->slot_id,
                         false,
                         data->record.seq12,
                         slot->sf_nom,
                         phase_err_ticks,
                         out_ack);
    return true;
}

bool intra_area_mgr_on_s_data_raw(intra_area_mgr_t *mgr,
                                  const uint8_t *raw_buf,
                                  size_t raw_len,
                                  int16_t phase_err_ticks,
                                  proto_s_ack_t *out_ack)
{
    proto_s_data_t decoded;

    if ((mgr == NULL) || (raw_buf == NULL) || (out_ack == NULL))
    {
        return false;
    }

    if (!proto_decode_s_data(raw_buf, raw_len, &decoded))
    {
        return false;
    }

    return intra_area_mgr_on_s_data(mgr, &decoded, phase_err_ticks, out_ack);
}

uint8_t intra_area_mgr_pick_pending(const intra_area_mgr_t *mgr,
                                    uint8_t max_count,
                                    uint16_t exclude_slot_mask,
                                    proto_record_t *out_records,
                                    intra_area_snap_t *out_snaps)
{
    uint8_t cands[PROTO_MAX_SENSORS_PER_AREA];
    uint8_t cand_count = 0U;
    uint8_t picked;
    uint8_t i;

    if ((mgr == NULL) ||
        (out_records == NULL) ||
        (out_snaps == NULL) ||
        (max_count == 0U))
    {
        return 0U;
    }

    for (i = 0U; i < PROTO_MAX_SENSORS_PER_AREA; i++)
    {
        if (mgr->slots[i].occupied &&
            mgr->slots[i].pending &&
            ((exclude_slot_mask & (uint16_t)(1U << i)) == 0U))
        {
            cands[cand_count] = i;
            cand_count++;
        }
    }

    /* 按 wait_age_sec 降序插入排序，同龄时按 slot_id 升序确定性破平。 */
    for (i = 1U; i < cand_count; i++)
    {
        uint8_t key = cands[i];
        uint8_t key_age = mgr->slots[key].wait_age_sec;
        uint8_t j = i;

        while (j > 0U)
        {
            uint8_t prev = cands[j - 1U];
            uint8_t prev_age = mgr->slots[prev].wait_age_sec;

            if ((key_age > prev_age) ||
                ((key_age == prev_age) && (key < prev)))
            {
                cands[j] = prev;
                j--;
            }
            else
            {
                break;
            }
        }

        cands[j] = key;
    }

    picked = (cand_count < max_count) ? cand_count : max_count;
    for (i = 0U; i < picked; i++)
    {
        uint8_t slot_id = cands[i];

        out_records[i] = mgr->slots[slot_id].record;
        out_snaps[i].slot_id = slot_id;
        out_snaps[i].snap_ver = mgr->slots[slot_id].ver;
    }

    return picked;
}

bool intra_area_mgr_retire_snapshot(intra_area_mgr_t *mgr,
                                    const intra_area_snap_t *snap)
{
    intra_area_slot_t *slot;

    if ((mgr == NULL) ||
        (snap == NULL) ||
        (snap->slot_id >= PROTO_MAX_SENSORS_PER_AREA))
    {
        return false;
    }

    slot = &mgr->slots[snap->slot_id];
    if (slot->occupied && slot->pending && (slot->ver == snap->snap_ver))
    {
        intra_area_clear_pending(slot);
        return true;
    }

    return false;
}

uint8_t intra_area_mgr_retire_batch(intra_area_mgr_t *mgr,
                                    const intra_area_snap_t *snaps,
                                    uint8_t count)
{
    uint8_t i;
    uint8_t retired = 0U;

    if ((mgr == NULL) || (snaps == NULL) || (count == 0U))
    {
        return 0U;
    }

    for (i = 0U; i < count; i++)
    {
        if (intra_area_mgr_retire_snapshot(mgr, &snaps[i]))
        {
            retired++;
        }
    }

    return retired;
}

uint8_t intra_area_mgr_tick(intra_area_mgr_t *mgr, uint32_t delta_sec)
{
    uint8_t i;
    uint8_t dropped = 0U;

    if (mgr == NULL)
    {
        return 0U;
    }

    for (i = 0U; i < PROTO_MAX_SENSORS_PER_AREA; i++)
    {
        intra_area_slot_t *slot = &mgr->slots[i];
        bool expired = false;

        if (!slot->occupied || !slot->pending)
        {
            continue;
        }

        if (delta_sec >= (uint32_t)(UINT8_MAX - slot->wait_age_sec))
        {
            slot->wait_age_sec = UINT8_MAX;
        }
        else
        {
            slot->wait_age_sec = (uint8_t)(slot->wait_age_sec +
                                           (uint8_t)delta_sec);
        }

        if ((slot->record.age4 >= PROTO_AGE4_MAX) ||
            (delta_sec >= PROTO_RECORD_MAX_AGE_SEC))
        {
            expired = true;
        }
        else
        {
            uint32_t total_rem = (uint32_t)slot->age_rem_sec + delta_sec;
            uint32_t steps = total_rem / PROTO_AGE_STEP_SEC;

            slot->age_rem_sec = (uint8_t)(total_rem % PROTO_AGE_STEP_SEC);
            if (steps > 0U)
            {
                if (!proto_record_advance_age(&slot->record,
                                              steps * PROTO_AGE_STEP_SEC))
                {
                    expired = true;
                }
            }
        }

        if (expired)
        {
            slot->record.age4 = PROTO_AGE4_MAX;
            intra_area_clear_pending(slot);
            slot->ver = (uint16_t)(slot->ver + 1U);
            mgr->dropped_expired_count =
                (uint16_t)(mgr->dropped_expired_count + 1U);
            dropped++;
        }
    }

    return dropped;
}
