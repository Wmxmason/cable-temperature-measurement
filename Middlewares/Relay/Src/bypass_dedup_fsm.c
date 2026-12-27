#include <string.h>

#include "bypass_dedup_fsm.h"

#define BYPASS_SRC_NOT_FOUND 0xFFU                                             /* 上游跟踪表未命中哨兵 */

/* uint16_t 饱和加法，防止大步长 tick 回绕。 */
static uint16_t sat_add_u16(uint16_t cur, uint32_t delta)
{
    uint32_t room = (uint32_t)(UINT16_MAX - cur);

    if (delta >= room)
    {
        return UINT16_MAX;
    }

    return (uint16_t)(cur + delta);
}

/* 清空旁路探测与失败计数，不影响 cooldown 与历史统计。 */
static void reset_probe_and_fail_state(bypass_dedup_fsm_t *fsm)
{
    fsm->link_fail_count = 0U;
    fsm->s1_fail_count = 0U;
    fsm->probe_consec_ok = 0U;
    fsm->probe_hist_idx = 0U;
    fsm->bypass_dwell_sec = 0U;
    fsm->probe_timer_sec = 0U;
    fsm->switchback_pending = false;
    (void)memset(fsm->probe_fwd_rssi, 0, sizeof(fsm->probe_fwd_rssi));
    (void)memset(fsm->probe_rev_rssi, 0, sizeof(fsm->probe_rev_rssi));
}

/* 核验四重非对称迟滞回切全部门禁（纯整数求和，零除法截断误差）。 */
static bool switchback_conditions_met(const bypass_dedup_fsm_t *fsm)
{
    int32_t min_sum;
    int32_t sum_fwd = 0;
    int32_t sum_rev = 0;
    uint8_t i;

    if (fsm->tx_state == BYPASS_TX_NORMAL)
    {
        return false;
    }
    if (fsm->probe_consec_ok < BYPASS_SWITCHBACK_PROBES)
    {
        return false;
    }
    if (fsm->bypass_dwell_sec < BYPASS_MIN_DWELL_SEC)
    {
        return false;
    }
    if (fsm->switchback_cooldown_sec != 0U)
    {
        return false;
    }

    min_sum = (int32_t)BYPASS_SWITCHBACK_PROBES *
              ((int32_t)fsm->strong_rssi_thr_dbm +
               (int32_t)BYPASS_SWITCHBACK_RSSI_MARGIN);
    for (i = 0U; i < BYPASS_SWITCHBACK_PROBES; i++)
    {
        sum_fwd += (int32_t)fsm->probe_fwd_rssi[i];
        sum_rev += (int32_t)fsm->probe_rev_rssi[i];
    }

    return (sum_fwd >= min_sum) && (sum_rev >= min_sum);
}

/* 按 hop_src 查找 Layer 1 跟踪表项。 */
static uint8_t find_src_slot(const bypass_dedup_fsm_t *fsm, uint16_t hop_src)
{
    uint8_t i;

    for (i = 0U; i < BYPASS_MAX_SRC_TRACK; i++)
    {
        if (fsm->src_table[i].valid && (fsm->src_table[i].hop_src == hop_src))
        {
            return i;
        }
    }

    return BYPASS_SRC_NOT_FOUND;
}

/* 比较两条记录的跨跳去重三元组 (area_id, sensor_id, seq12)。 */
static bool record_matches_key(const proto_record_t *a,
                               uint16_t area_id,
                               uint16_t sensor_id,
                               uint16_t seq12)
{
    uint16_t seq_a = (uint16_t)(a->seq12 & PROTO_SEQ12_MASK);
    uint16_t seq_b = (uint16_t)(seq12 & PROTO_SEQ12_MASK);

    return (a->area_id == area_id) &&
           (a->sensor_id == sensor_id) &&
           (seq_a == seq_b);
}

/* 查询记录是否已存在于 Layer 2 滑窗去重环中。 */
static bool dedup_ring_contains(const bypass_dedup_fsm_t *fsm,
                                const proto_record_t *rec)
{
    uint8_t i;

    for (i = 0U; i < fsm->dedup_count; i++)
    {
        const bypass_dedup_entry_t *entry = &fsm->dedup_ring[i];

        if (record_matches_key(rec,
                               entry->area_id,
                               entry->sensor_id,
                               entry->seq12))
        {
            return true;
        }
    }

    return false;
}

/* 校验 AGG_DATA 帧记录数范围。 */
static bool agg_record_count_valid(const proto_agg_data_t *frame)
{
    return (frame->record_count >= 1U) &&
           (frame->record_count <= PROTO_AGG_MAX_RECORDS_50K);
}

bool bypass_fsm_init(bypass_dedup_fsm_t *fsm,
                     uint16_t primary_dst,
                     uint16_t bypass_dst,
                     bool has_bypass_target,
                     int8_t strong_rssi_thr_dbm)
{
    if (fsm == NULL)
    {
        return false;
    }

    (void)memset(fsm, 0, sizeof(*fsm));
    fsm->tx_state = BYPASS_TX_NORMAL;
    fsm->primary_dst = primary_dst;
    fsm->bypass_dst = bypass_dst;
    fsm->has_bypass_target = has_bypass_target;
    fsm->strong_rssi_thr_dbm = strong_rssi_thr_dbm;
    return true;
}

void bypass_fsm_set_targets(bypass_dedup_fsm_t *fsm,
                            uint16_t primary_dst,
                            uint16_t bypass_dst,
                            bool has_bypass_target)
{
    bool primary_changed;
    bool bypass_changed;

    if (fsm == NULL)
    {
        return;
    }

    primary_changed = (primary_dst != fsm->primary_dst);
    bypass_changed = (bypass_dst != fsm->bypass_dst);

    fsm->primary_dst = primary_dst;
    fsm->bypass_dst = bypass_dst;
    fsm->has_bypass_target = has_bypass_target;

    if (primary_changed ||
        (!has_bypass_target && (fsm->tx_state != BYPASS_TX_NORMAL)))
    {
        fsm->tx_state = BYPASS_TX_NORMAL;
        reset_probe_and_fail_state(fsm);
        if (primary_changed)
        {
            fsm->switchback_cooldown_sec = 0U;
        }
    }
    else if (bypass_changed &&
             has_bypass_target &&
             (fsm->tx_state != BYPASS_TX_NORMAL))
    {
        fsm->tx_state = BYPASS_TX_S1_50K;
        fsm->s1_fail_count = 0U;
    }
}

bypass_tx_state_t bypass_fsm_tx_state(const bypass_dedup_fsm_t *fsm)
{
    if (fsm == NULL)
    {
        return BYPASS_TX_NORMAL;
    }

    return fsm->tx_state;
}

bool bypass_fsm_is_bypass_active(const bypass_dedup_fsm_t *fsm)
{
    return (fsm != NULL) && (fsm->tx_state != BYPASS_TX_NORMAL);
}

bool bypass_fsm_use_lrm(const bypass_dedup_fsm_t *fsm)
{
    return (fsm != NULL) && (fsm->tx_state == BYPASS_TX_WBYP_LRM);
}

uint16_t bypass_fsm_active_dst(const bypass_dedup_fsm_t *fsm)
{
    if (fsm == NULL)
    {
        return 0U;
    }

    return (fsm->tx_state == BYPASS_TX_NORMAL) ?
           fsm->primary_dst : fsm->bypass_dst;
}

bool bypass_fsm_sustained_60s(const bypass_dedup_fsm_t *fsm)
{
    return (fsm != NULL) &&
           (fsm->tx_state != BYPASS_TX_NORMAL) &&
           (fsm->bypass_dwell_sec >= BYPASS_SUSTAINED_RECOMPUTE_SEC);
}

bool bypass_fsm_probe_due(const bypass_dedup_fsm_t *fsm)
{
    return (fsm != NULL) &&
           (fsm->tx_state != BYPASS_TX_NORMAL) &&
           (fsm->probe_timer_sec >= BYPASS_PROBE_INTERVAL_SEC);
}

void bypass_fsm_on_tx_ack(bypass_dedup_fsm_t *fsm,
                          proto_flow_ctrl_t flow_ctrl)
{
    if (fsm == NULL)
    {
        return;
    }
    if ((uint32_t)flow_ctrl > (uint32_t)PROTO_FLOW_BUSY_HOLD)
    {
        return;
    }

    /* OK / WARN_PACE / BUSY_HOLD 均为有效物理 ACK，全部清零失败计数。 */
    fsm->link_fail_count = 0U;
    fsm->s1_fail_count = 0U;
}

bool bypass_fsm_on_tx_timeout(bypass_dedup_fsm_t *fsm)
{
    if (fsm == NULL)
    {
        return false;
    }

    if (fsm->tx_state == BYPASS_TX_NORMAL)
    {
        if (fsm->link_fail_count < UINT8_MAX)
        {
            fsm->link_fail_count++;
        }
        if (fsm->has_bypass_target &&
            (fsm->link_fail_count >= BYPASS_FAIL_THRESHOLD))
        {
            fsm->tx_state = BYPASS_TX_S1_50K;
            reset_probe_and_fail_state(fsm);
            if (fsm->bypass_enter_count < UINT16_MAX)
            {
                fsm->bypass_enter_count++;
            }
            return true;
        }
        return false;
    }

    if (fsm->tx_state == BYPASS_TX_S1_50K)
    {
        if (fsm->s1_fail_count < UINT8_MAX)
        {
            fsm->s1_fail_count++;
        }
        if (fsm->s1_fail_count >= BYPASS_S1_FAIL_THRESHOLD)
        {
            fsm->tx_state = BYPASS_TX_WBYP_LRM;
            fsm->s1_fail_count = 0U;
            return true;
        }
        return false;
    }

    return false;
}

bool bypass_fsm_on_s1_lbt_busy(bypass_dedup_fsm_t *fsm)
{
    if ((fsm == NULL) || (fsm->tx_state != BYPASS_TX_S1_50K))
    {
        return false;
    }

    fsm->tx_state = BYPASS_TX_WBYP_LRM;
    fsm->s1_fail_count = 0U;
    return true;
}

bool bypass_fsm_on_link_probe_reply(bypass_dedup_fsm_t *fsm,
                                    int8_t rssi_fwd_dbm,
                                    int8_t rssi_rev_dbm,
                                    bool has_inflight)
{
    if ((fsm == NULL) || (fsm->tx_state == BYPASS_TX_NORMAL))
    {
        return false;
    }

    fsm->probe_timer_sec = 0U;
    fsm->probe_fwd_rssi[fsm->probe_hist_idx] = rssi_fwd_dbm;
    fsm->probe_rev_rssi[fsm->probe_hist_idx] = rssi_rev_dbm;
    fsm->probe_hist_idx =
        (uint8_t)((fsm->probe_hist_idx + 1U) % BYPASS_SWITCHBACK_PROBES);

    if (fsm->probe_consec_ok < UINT8_MAX)
    {
        fsm->probe_consec_ok++;
    }

    return bypass_fsm_try_switchback(fsm, has_inflight);
}

void bypass_fsm_on_link_probe_timeout(bypass_dedup_fsm_t *fsm)
{
    if (fsm == NULL)
    {
        return;
    }

    fsm->probe_consec_ok = 0U;
    fsm->probe_hist_idx = 0U;
    fsm->probe_timer_sec = 0U;
    fsm->switchback_pending = false;
    (void)memset(fsm->probe_fwd_rssi, 0, sizeof(fsm->probe_fwd_rssi));
    (void)memset(fsm->probe_rev_rssi, 0, sizeof(fsm->probe_rev_rssi));
}

bool bypass_fsm_try_switchback(bypass_dedup_fsm_t *fsm, bool has_inflight)
{
    if (fsm == NULL)
    {
        return false;
    }

    if (!switchback_conditions_met(fsm))
    {
        fsm->switchback_pending = false;
        return false;
    }

    if (has_inflight)
    {
        fsm->switchback_pending = true;
        return false;
    }

    fsm->tx_state = BYPASS_TX_NORMAL;
    reset_probe_and_fail_state(fsm);
    fsm->switchback_cooldown_sec = BYPASS_SWITCHBACK_COOLDOWN_SEC;
    if (fsm->switchback_count < UINT16_MAX)
    {
        fsm->switchback_count++;
    }
    return true;
}

void bypass_fsm_tick(bypass_dedup_fsm_t *fsm, uint32_t delta_sec)
{
    if (fsm == NULL)
    {
        return;
    }

    if (fsm->tx_state != BYPASS_TX_NORMAL)
    {
        fsm->bypass_dwell_sec = sat_add_u16(fsm->bypass_dwell_sec, delta_sec);
        fsm->probe_timer_sec = sat_add_u16(fsm->probe_timer_sec, delta_sec);
    }

    if (fsm->switchback_cooldown_sec > 0U)
    {
        if (delta_sec >= (uint32_t)fsm->switchback_cooldown_sec)
        {
            fsm->switchback_cooldown_sec = 0U;
        }
        else
        {
            fsm->switchback_cooldown_sec =
                (uint16_t)(fsm->switchback_cooldown_sec - delta_sec);
        }
    }
}

bool bypass_dedup_filter_rx(const bypass_dedup_fsm_t *fsm,
                            const proto_agg_data_t *frame,
                            proto_record_t *out_new_records,
                            uint8_t *out_new_count,
                            bool *out_batch_dup)
{
    uint8_t src_idx;
    uint8_t out_n = 0U;
    uint8_t i;
    uint8_t j;

    if ((fsm == NULL) ||
        (frame == NULL) ||
        (out_new_records == NULL) ||
        (out_new_count == NULL))
    {
        return false;
    }
    if (!agg_record_count_valid(frame))
    {
        return false;
    }

    /* Layer 1：同一上游源相同 batch_seq 整批重复。 */
    src_idx = find_src_slot(fsm, frame->hop_src);
    if ((src_idx != BYPASS_SRC_NOT_FOUND) &&
        (fsm->src_table[src_idx].last_batch_seq == frame->batch_seq))
    {
        *out_new_count = 0U;
        if (out_batch_dup != NULL)
        {
            *out_batch_dup = true;
        }
        return true;
    }

    /* Layer 2：跨跳 32 条滑窗去重及批内自去重。 */
    for (i = 0U; i < frame->record_count; i++)
    {
        const proto_record_t *rec = &frame->records[i];
        bool intra_dup = false;

        if (dedup_ring_contains(fsm, rec))
        {
            continue;
        }

        for (j = 0U; j < out_n; j++)
        {
            if (record_matches_key(rec,
                                   out_new_records[j].area_id,
                                   out_new_records[j].sensor_id,
                                   out_new_records[j].seq12))
            {
                intra_dup = true;
                break;
            }
        }

        if (!intra_dup)
        {
            out_new_records[out_n] = *rec;
            out_n++;
        }
    }

    *out_new_count = out_n;
    if (out_batch_dup != NULL)
    {
        *out_batch_dup = false;
    }
    return true;
}

bool bypass_dedup_commit_rx(bypass_dedup_fsm_t *fsm,
                            const proto_agg_data_t *frame,
                            const proto_record_t *accepted_records,
                            uint8_t accepted_count)
{
    uint8_t src_idx;
    uint8_t i;
    uint16_t dup_n;

    if ((fsm == NULL) || (frame == NULL))
    {
        return false;
    }
    if (!agg_record_count_valid(frame) ||
        (accepted_count > frame->record_count))
    {
        return false;
    }
    if ((accepted_count > 0U) && (accepted_records == NULL))
    {
        return false;
    }

    src_idx = find_src_slot(fsm, frame->hop_src);
    if ((src_idx != BYPASS_SRC_NOT_FOUND) &&
        (fsm->src_table[src_idx].last_batch_seq == frame->batch_seq))
    {
        if (fsm->l1_dup_count < UINT16_MAX)
        {
            fsm->l1_dup_count++;
        }
        return true;
    }

    if (src_idx == BYPASS_SRC_NOT_FOUND)
    {
        /* 优先占用空闲槽位，表满后按 src_rr_idx 轮转覆盖。 */
        for (i = 0U; i < BYPASS_MAX_SRC_TRACK; i++)
        {
            if (!fsm->src_table[i].valid)
            {
                src_idx = i;
                break;
            }
        }
        if (src_idx == BYPASS_SRC_NOT_FOUND)
        {
            src_idx = fsm->src_rr_idx;
            fsm->src_rr_idx =
                (uint8_t)((fsm->src_rr_idx + 1U) % BYPASS_MAX_SRC_TRACK);
        }
        fsm->src_table[src_idx].hop_src = frame->hop_src;
        fsm->src_table[src_idx].valid = true;
    }
    fsm->src_table[src_idx].last_batch_seq = frame->batch_seq;

    dup_n = (uint16_t)(frame->record_count - accepted_count);
    fsm->l2_dup_count = sat_add_u16(fsm->l2_dup_count, dup_n);

    for (i = 0U; i < accepted_count; i++)
    {
        bypass_dedup_entry_t *slot = &fsm->dedup_ring[fsm->dedup_write_idx];

        slot->area_id = accepted_records[i].area_id;
        slot->sensor_id = accepted_records[i].sensor_id;
        slot->seq12 = (uint16_t)(accepted_records[i].seq12 & PROTO_SEQ12_MASK);

        fsm->dedup_write_idx =
            (uint8_t)((fsm->dedup_write_idx + 1U) % BYPASS_DEDUP_RING_SIZE);
        if (fsm->dedup_count < BYPASS_DEDUP_RING_SIZE)
        {
            fsm->dedup_count++;
        }
    }

    return true;
}
