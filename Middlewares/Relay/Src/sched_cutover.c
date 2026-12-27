#include "sched_cutover.h"

#include <string.h>

/**
 * @brief 判断空间复用因子 M 是否处于合法区间 [3, 6]。
 */
static bool is_valid_reuse_m(uint8_t reuse_m)
{
    return (reuse_m >= SCHED_M_MIN) && (reuse_m <= SCHED_M_MAX);
}

/**
 * @brief 在热切换挂装/已提交期间，强制将旧表许可截止钳位至 act_sf - 1。
 */
static void clamp_active_lease_before_act(sched_cutover_ctrl_t *ctrl)
{
    if (ctrl->lease_valid && TIME_AFTER_EQ(ctrl->lease_until_sf, ctrl->act_sf))
    {
        ctrl->lease_until_sf = (uint32_t)(ctrl->act_sf - 1U);
    }
}

/**
 * @brief 清空单个邻域统计条目。
 */
static void clear_neighbor_entry(sched_neighbor_t *entry)
{
    (void)memset(entry, 0, sizeof(*entry));
}

/**
 * @brief 协调者与非协调者共用的备表校验与挂装逻辑。
 */
static bool validate_and_stage_common(sched_cutover_ctrl_t *ctrl,
                                      const sched_table_t *backup_table,
                                      uint32_t now_sf,
                                      uint32_t act_sf,
                                      uint32_t backup_lease_until_sf,
                                      uint32_t expected_ready_mask,
                                      bool is_coordinator)
{
    if ((ctrl == NULL) || (backup_table == NULL))
    {
        return false;
    }
    if ((!ctrl->active.valid) || (!backup_table->valid))
    {
        return false;
    }
    if (ctrl->cutover_state != SCHED_CUTOVER_IDLE)
    {
        return false;
    }
    if ((backup_table->sched_ver > PROTO_SCHED_VER_MAX)
        || (!is_valid_reuse_m(backup_table->reuse_m)))
    {
        return false;
    }
    if (backup_table->sched_ver == ctrl->active.sched_ver)
    {
        return false;
    }
    if (TIME_DIFF(act_sf, now_sf) < (int32_t)SCHED_MIN_CUTOVER_LEAD_SF)
    {
        return false;
    }
    if (TIME_BEFORE(backup_lease_until_sf, act_sf))
    {
        return false;
    }

    ctrl->backup = *backup_table;
    ctrl->act_sf = act_sf;
    ctrl->backup_lease_until_sf = backup_lease_until_sf;
    ctrl->expected_ready_mask = expected_ready_mask;
    ctrl->received_ready_mask = 0U;
    ctrl->is_quorum_coordinator = is_coordinator;
    ctrl->cutover_state = SCHED_CUTOVER_STAGED;
    clamp_active_lease_before_act(ctrl);
    return true;
}

/**
 * @brief 在 STAGED 态回滚未完成的热切换并递增中止计数。
 */
static void abort_staged_cutover(sched_cutover_ctrl_t *ctrl)
{
    ctrl->backup.valid = false;
    ctrl->expected_ready_mask = 0U;
    ctrl->received_ready_mask = 0U;
    ctrl->is_quorum_coordinator = false;
    ctrl->cutover_state = SCHED_CUTOVER_IDLE;
    if (ctrl->cutover_abort_count < UINT16_MAX)
    {
        ctrl->cutover_abort_count = (uint16_t)(ctrl->cutover_abort_count + 1U);
    }
}

uint8_t sched_hop_phase(uint8_t hop_index, uint8_t reuse_m)
{
    if (!is_valid_reuse_m(reuse_m))
    {
        return SCHED_INVALID_PHASE;
    }

    return (uint8_t)(hop_index % reuse_m);
}

uint8_t sched_hop_channel(uint8_t hop_index, uint8_t reuse_m)
{
    uint32_t group;
    uint32_t phase;

    if (!is_valid_reuse_m(reuse_m))
    {
        return SCHED_INVALID_CHANNEL;
    }

    group = (uint32_t)(hop_index / reuse_m);
    phase = (uint32_t)(hop_index % reuse_m);
    return (uint8_t)((group + phase) % PROTO_CHANNEL_COUNT);
}

bool sched_calc_global_slot(uint32_t sf_idx,
                            uint8_t p_slot,
                            uint16_t *out_global_slot)
{
    uint32_t sf_mod;
    uint32_t group;
    uint32_t in_group;
    uint32_t global_slot;

    if (out_global_slot == NULL)
    {
        return false;
    }

    sf_mod = sf_idx % PROTO_SUPERFRAMES_PER_CYCLE;
    group = sf_mod / 3U;
    in_group = sf_mod % 3U;

    if (in_group == 2U)
    {
        if (p_slot >= SCHED_SLOTS_PER_WBYP_SF)
        {
            return false;
        }
        global_slot = (group * SCHED_SLOTS_PER_3SF)
                      + (2U * SCHED_SLOTS_PER_NORMAL_SF)
                      + (uint32_t)p_slot;
    }
    else
    {
        if (p_slot >= SCHED_SLOTS_PER_NORMAL_SF)
        {
            return false;
        }
        global_slot = (group * SCHED_SLOTS_PER_3SF)
                      + (in_group * SCHED_SLOTS_PER_NORMAL_SF)
                      + (uint32_t)p_slot;
    }

    *out_global_slot = (uint16_t)global_slot;
    return true;
}

bool sched_verify_isolation(uint8_t reuse_m,
                            uint8_t hop_count,
                            uint8_t *out_min_cochannel_dist)
{
    uint16_t h1;
    uint16_t h2;
    uint8_t min_dist;
    bool distinct_3;
    uint8_t expected_dist;

    if ((!is_valid_reuse_m(reuse_m)) || (hop_count == 0U))
    {
        return false;
    }

    distinct_3 = true;
    for (h1 = 0U; h1 < (uint16_t)hop_count; h1++)
    {
        uint8_t p0 = sched_hop_phase((uint8_t)h1, reuse_m);
        if ((h1 + 1U) < (uint16_t)hop_count)
        {
            if (p0 == sched_hop_phase((uint8_t)(h1 + 1U), reuse_m))
            {
                distinct_3 = false;
            }
        }
        if ((h1 + 2U) < (uint16_t)hop_count)
        {
            if (p0 == sched_hop_phase((uint8_t)(h1 + 2U), reuse_m))
            {
                distinct_3 = false;
            }
        }
    }

    min_dist = 0xFFU;
    for (h1 = 0U; h1 < (uint16_t)hop_count; h1++)
    {
        uint8_t p1 = sched_hop_phase((uint8_t)h1, reuse_m);
        uint8_t c1 = sched_hop_channel((uint8_t)h1, reuse_m);

        for (h2 = (uint16_t)(h1 + 1U); h2 < (uint16_t)hop_count; h2++)
        {
            if ((p1 == sched_hop_phase((uint8_t)h2, reuse_m))
                && (c1 == sched_hop_channel((uint8_t)h2, reuse_m)))
            {
                uint8_t dist = (uint8_t)(h2 - h1);
                if (dist < min_dist)
                {
                    min_dist = dist;
                }
            }
        }
    }

    if (out_min_cochannel_dist != NULL)
    {
        *out_min_cochannel_dist = min_dist;
    }

    expected_dist = (uint8_t)(PROTO_CHANNEL_COUNT * reuse_m);
    if (hop_count > expected_dist)
    {
        return distinct_3 && (min_dist == expected_dist);
    }

    return distinct_3 && (min_dist == 0xFFU);
}

bool sched_build_node_table(uint8_t sched_ver,
                            uint8_t reuse_m,
                            uint8_t hop_index,
                            bool has_rx_upstream,
                            uint16_t primary_dst,
                            uint16_t bypass_dst,
                            bool has_bypass_target,
                            sched_table_t *out_table)
{
    sched_table_t tbl;

    if (out_table == NULL)
    {
        return false;
    }
    if ((sched_ver > PROTO_SCHED_VER_MAX) || (!is_valid_reuse_m(reuse_m)))
    {
        return false;
    }
    if ((hop_index == 0U) && has_rx_upstream)
    {
        return false;
    }
    if (has_bypass_target && (hop_index == UINT8_MAX))
    {
        return false;
    }

    (void)memset(&tbl, 0, sizeof(tbl));
    tbl.primary_dst = primary_dst;
    tbl.bypass_dst = has_bypass_target ? bypass_dst : 0U;
    tbl.sched_ver = sched_ver;
    tbl.reuse_m = reuse_m;
    tbl.hop_index = hop_index;
    tbl.tx_phase = sched_hop_phase(hop_index, reuse_m);
    tbl.tx_channel = sched_hop_channel(hop_index, reuse_m);
    tbl.has_rx_upstream = has_rx_upstream;
    if (has_rx_upstream)
    {
        tbl.rx_phase = sched_hop_phase((uint8_t)(hop_index - 1U), reuse_m);
        tbl.rx_channel = sched_hop_channel((uint8_t)(hop_index - 1U), reuse_m);
    }
    else
    {
        tbl.rx_phase = SCHED_INVALID_PHASE;
        tbl.rx_channel = SCHED_INVALID_CHANNEL;
    }

    tbl.has_bypass_target = has_bypass_target;
    if (has_bypass_target)
    {
        tbl.bypass_tx_phase = sched_hop_phase((uint8_t)(hop_index + 1U),
                                              reuse_m);
        tbl.bypass_tx_channel = sched_hop_channel((uint8_t)(hop_index + 1U),
                                                  reuse_m);
    }
    else
    {
        tbl.bypass_tx_phase = SCHED_INVALID_PHASE;
        tbl.bypass_tx_channel = SCHED_INVALID_CHANNEL;
    }

    tbl.valid = true;
    *out_table = tbl;
    return true;
}

sched_slot_role_t sched_query_slot_role(const sched_table_t *table,
                                        uint32_t sf_idx,
                                        uint8_t p_slot,
                                        bool bypass_s1_active,
                                        uint8_t *out_channel)
{
    uint16_t global_slot;
    uint8_t phase;

    if (out_channel != NULL)
    {
        *out_channel = SCHED_INVALID_CHANNEL;
    }

    if ((table == NULL) || (!table->valid) || (!is_valid_reuse_m(table->reuse_m)))
    {
        return SCHED_ROLE_IDLE;
    }
    if (p_slot >= SCHED_SLOTS_PER_NORMAL_SF)
    {
        return SCHED_ROLE_IDLE;
    }

    if (!sched_calc_global_slot(sf_idx, p_slot, &global_slot))
    {
        return SCHED_ROLE_WBYP;
    }

    phase = (uint8_t)(global_slot % table->reuse_m);
    if (table->has_rx_upstream && (phase == table->rx_phase))
    {
        if (out_channel != NULL)
        {
            *out_channel = table->rx_channel;
        }
        return SCHED_ROLE_RX_UPSTREAM;
    }

    if (bypass_s1_active)
    {
        if (table->has_bypass_target && (phase == table->bypass_tx_phase))
        {
            if (out_channel != NULL)
            {
                *out_channel = table->bypass_tx_channel;
            }
            return SCHED_ROLE_TX_BYPASS_S1;
        }
        return SCHED_ROLE_IDLE;
    }

    if (phase == table->tx_phase)
    {
        if (out_channel != NULL)
        {
            *out_channel = table->tx_channel;
        }
        return SCHED_ROLE_TX_PRIMARY;
    }

    return SCHED_ROLE_IDLE;
}

bool sched_ctrl_init(sched_cutover_ctrl_t *ctrl,
                     uint16_t self_area_id,
                     int8_t weak_rssi_thr_dbm,
                     int8_t strong_rssi_thr_dbm,
                     const sched_table_t *initial_table,
                     uint32_t initial_lease_until_sf)
{
    if ((ctrl == NULL) || (initial_table == NULL) || (!initial_table->valid))
    {
        return false;
    }
    if ((initial_table->sched_ver > PROTO_SCHED_VER_MAX)
        || (!is_valid_reuse_m(initial_table->reuse_m)))
    {
        return false;
    }
    if (weak_rssi_thr_dbm > strong_rssi_thr_dbm)
    {
        return false;
    }

    (void)memset(ctrl, 0, sizeof(*ctrl));
    ctrl->self_area_id = self_area_id;
    ctrl->weak_rssi_thr_dbm = weak_rssi_thr_dbm;
    ctrl->strong_rssi_thr_dbm = strong_rssi_thr_dbm;
    ctrl->cutover_state = SCHED_CUTOVER_IDLE;
    ctrl->recompute_reason = SCHED_RECOMPUTE_NONE;
    ctrl->active = *initial_table;
    ctrl->backup.valid = false;
    ctrl->lease_until_sf = initial_lease_until_sf;
    ctrl->lease_valid = true;
    ctrl->recompute_needed = false;
    ctrl->version_mismatch_muted = false;
    return true;
}

bool sched_ctrl_record_neighbor_rssi(sched_cutover_ctrl_t *ctrl,
                                     uint16_t neighbor_id,
                                     uint8_t hop_distance,
                                     int8_t rssi_dbm)
{
    size_t i;
    size_t target_idx;
    bool found;
    bool evicted_had_graph;
    sched_neighbor_t *entry;
    bool prev_weak;
    bool prev_strong;

    if ((ctrl == NULL) || (neighbor_id == ctrl->self_area_id))
    {
        return false;
    }

    found = false;
    target_idx = SCHED_MAX_NEIGHBORS;
    for (i = 0U; i < SCHED_MAX_NEIGHBORS; i++)
    {
        if (ctrl->neighbors[i].valid
            && (ctrl->neighbors[i].neighbor_id == neighbor_id))
        {
            target_idx = i;
            found = true;
            break;
        }
    }

    if (found)
    {
        entry = &ctrl->neighbors[target_idx];
        prev_weak = entry->in_weak_c;
        prev_strong = entry->in_strong_u;

        if (entry->sample_count == UINT16_MAX)
        {
            entry->rssi_sum_dbm = (int32_t)entry->avg_rssi_dbm;
            entry->sample_count = 1U;
        }

        entry->rssi_sum_dbm += (int32_t)rssi_dbm;
        entry->sample_count = (uint16_t)(entry->sample_count + 1U);
        entry->avg_rssi_dbm = (int8_t)(entry->rssi_sum_dbm
                                       / (int32_t)entry->sample_count);
        entry->hop_distance = hop_distance;
        entry->age_sec = 0U;
        entry->in_weak_c = (entry->avg_rssi_dbm >= ctrl->weak_rssi_thr_dbm);
        entry->in_strong_u = (entry->avg_rssi_dbm >= ctrl->strong_rssi_thr_dbm);

        if ((entry->in_weak_c != prev_weak)
            || (entry->in_strong_u != prev_strong))
        {
            ctrl->recompute_needed = true;
            ctrl->recompute_reason = SCHED_RECOMPUTE_GRAPH_CHANGE;
        }
        return true;
    }

    for (i = 0U; i < SCHED_MAX_NEIGHBORS; i++)
    {
        if (!ctrl->neighbors[i].valid)
        {
            target_idx = i;
            break;
        }
    }

    evicted_had_graph = false;
    if (target_idx == SCHED_MAX_NEIGHBORS)
    {
        uint16_t max_age = ctrl->neighbors[0].age_sec;
        target_idx = 0U;
        for (i = 1U; i < SCHED_MAX_NEIGHBORS; i++)
        {
            if (ctrl->neighbors[i].age_sec > max_age)
            {
                max_age = ctrl->neighbors[i].age_sec;
                target_idx = i;
            }
        }
        evicted_had_graph = ctrl->neighbors[target_idx].in_weak_c
                            || ctrl->neighbors[target_idx].in_strong_u;
    }

    entry = &ctrl->neighbors[target_idx];
    clear_neighbor_entry(entry);
    entry->neighbor_id = neighbor_id;
    entry->age_sec = 0U;
    entry->rssi_sum_dbm = (int32_t)rssi_dbm;
    entry->sample_count = 1U;
    entry->hop_distance = hop_distance;
    entry->avg_rssi_dbm = rssi_dbm;
    entry->valid = true;
    entry->in_weak_c = (rssi_dbm >= ctrl->weak_rssi_thr_dbm);
    entry->in_strong_u = (rssi_dbm >= ctrl->strong_rssi_thr_dbm);

    if (evicted_had_graph || entry->in_weak_c || entry->in_strong_u)
    {
        ctrl->recompute_needed = true;
        ctrl->recompute_reason = SCHED_RECOMPUTE_GRAPH_CHANGE;
    }
    return true;
}

uint8_t sched_ctrl_recommend_reuse_m(const sched_cutover_ctrl_t *ctrl)
{
    size_t i;
    bool found_weak;
    uint8_t max_hop;

    if (ctrl == NULL)
    {
        return SCHED_M_DEFAULT;
    }

    found_weak = false;
    max_hop = 0U;
    for (i = 0U; i < SCHED_MAX_NEIGHBORS; i++)
    {
        if (ctrl->neighbors[i].valid && ctrl->neighbors[i].in_weak_c)
        {
            if ((!found_weak) || (ctrl->neighbors[i].hop_distance > max_hop))
            {
                max_hop = ctrl->neighbors[i].hop_distance;
                found_weak = true;
            }
        }
    }

    if (!found_weak)
    {
        return SCHED_M_DEFAULT;
    }
    if (max_hop <= 1U)
    {
        return 3U;
    }
    if (max_hop == 2U)
    {
        return 4U;
    }
    if (max_hop == 3U)
    {
        return 5U;
    }
    return 6U;
}

void sched_ctrl_on_bypass_sustained(sched_cutover_ctrl_t *ctrl,
                                    bool sustained_60s)
{
    if (ctrl == NULL)
    {
        return;
    }

    if (sustained_60s)
    {
        ctrl->recompute_needed = true;
        ctrl->recompute_reason = SCHED_RECOMPUTE_BYPASS_60S;
    }
}

void sched_ctrl_clear_recompute_flag(sched_cutover_ctrl_t *ctrl)
{
    if (ctrl == NULL)
    {
        return;
    }

    ctrl->recompute_needed = false;
    ctrl->recompute_reason = SCHED_RECOMPUTE_NONE;
}

void sched_ctrl_neighbor_tick(sched_cutover_ctrl_t *ctrl, uint32_t delta_sec)
{
    size_t i;
    bool graph_changed;

    if (ctrl == NULL)
    {
        return;
    }

    graph_changed = false;
    for (i = 0U; i < SCHED_MAX_NEIGHBORS; i++)
    {
        if (ctrl->neighbors[i].valid)
        {
            if ((delta_sec >= (uint32_t)SCHED_NEIGHBOR_STALE_SEC)
                || ((uint32_t)ctrl->neighbors[i].age_sec
                    >= ((uint32_t)SCHED_NEIGHBOR_STALE_SEC - delta_sec)))
            {
                if (ctrl->neighbors[i].in_weak_c
                    || ctrl->neighbors[i].in_strong_u)
                {
                    graph_changed = true;
                }
                clear_neighbor_entry(&ctrl->neighbors[i]);
            }
            else
            {
                ctrl->neighbors[i].age_sec = (uint16_t)(
                    (uint32_t)ctrl->neighbors[i].age_sec + delta_sec);
            }
        }
    }

    if (graph_changed)
    {
        ctrl->recompute_needed = true;
        ctrl->recompute_reason = SCHED_RECOMPUTE_GRAPH_CHANGE;
    }
}

bool sched_ctrl_stage_backup(sched_cutover_ctrl_t *ctrl,
                             const sched_table_t *backup_table,
                             uint32_t now_sf,
                             uint32_t act_sf,
                             uint32_t backup_lease_until_sf,
                             uint32_t expected_ready_mask)
{
    if (expected_ready_mask == 0U)
    {
        return false;
    }

    return validate_and_stage_common(ctrl, backup_table, now_sf, act_sf,
                                     backup_lease_until_sf,
                                     expected_ready_mask, true);
}

bool sched_ctrl_stage_follower_backup(sched_cutover_ctrl_t *ctrl,
                                      const sched_table_t *backup_table,
                                      uint32_t now_sf,
                                      uint32_t act_sf,
                                      uint32_t backup_lease_until_sf)
{
    return validate_and_stage_common(ctrl, backup_table, now_sf, act_sf,
                                     backup_lease_until_sf, 0U, false);
}

bool sched_ctrl_on_sched_ready(sched_cutover_ctrl_t *ctrl,
                               uint8_t node_bit,
                               uint8_t backup_ver,
                               uint32_t now_sf)
{
    uint32_t deadline_sf;

    if (ctrl == NULL)
    {
        return false;
    }
    if ((!ctrl->is_quorum_coordinator)
        || (ctrl->cutover_state != SCHED_CUTOVER_STAGED))
    {
        return false;
    }
    if (node_bit >= SCHED_MAX_QUORUM_NODES)
    {
        return false;
    }
    if ((!ctrl->backup.valid) || (backup_ver != ctrl->backup.sched_ver))
    {
        return false;
    }

    deadline_sf = (uint32_t)(ctrl->act_sf - SCHED_READY_LEAD_SF);
    if (!TIME_BEFORE(now_sf, deadline_sf))
    {
        return false;
    }

    ctrl->received_ready_mask |= ((uint32_t)1U << node_bit);
    if ((ctrl->received_ready_mask & ctrl->expected_ready_mask)
        == ctrl->expected_ready_mask)
    {
        ctrl->cutover_state = SCHED_CUTOVER_COMMITTED;
        clamp_active_lease_before_act(ctrl);
        return true;
    }

    return false;
}

bool sched_ctrl_commit_backup(sched_cutover_ctrl_t *ctrl,
                              uint8_t backup_ver,
                              uint32_t now_sf)
{
    if (ctrl == NULL)
    {
        return false;
    }
    if (ctrl->is_quorum_coordinator
        || (ctrl->cutover_state != SCHED_CUTOVER_STAGED))
    {
        return false;
    }
    if ((!ctrl->backup.valid) || (backup_ver != ctrl->backup.sched_ver))
    {
        return false;
    }
    if (!TIME_BEFORE(now_sf, ctrl->act_sf))
    {
        return false;
    }

    ctrl->cutover_state = SCHED_CUTOVER_COMMITTED;
    clamp_active_lease_before_act(ctrl);
    return true;
}

bool sched_ctrl_renew_lease(sched_cutover_ctrl_t *ctrl,
                            uint8_t sched_ver,
                            uint32_t new_lease_until_sf)
{
    uint32_t effective_lease;

    if ((ctrl == NULL) || (!ctrl->active.valid))
    {
        return false;
    }
    if (sched_ver != ctrl->active.sched_ver)
    {
        return false;
    }

    effective_lease = new_lease_until_sf;
    if ((ctrl->cutover_state != SCHED_CUTOVER_IDLE)
        && TIME_AFTER_EQ(effective_lease, ctrl->act_sf))
    {
        effective_lease = (uint32_t)(ctrl->act_sf - 1U);
    }

    if (ctrl->lease_valid && (!ctrl->version_mismatch_muted))
    {
        if (ctrl->cutover_state != SCHED_CUTOVER_IDLE)
        {
            clamp_active_lease_before_act(ctrl);
        }
        if (TIME_AFTER_EQ(effective_lease, ctrl->lease_until_sf))
        {
            ctrl->lease_until_sf = effective_lease;
        }
    }
    else
    {
        ctrl->lease_until_sf = effective_lease;
        ctrl->lease_valid = true;
        ctrl->version_mismatch_muted = false;
    }

    return true;
}

bool sched_ctrl_step_sf(sched_cutover_ctrl_t *ctrl, uint32_t now_sf)
{
    uint32_t abort_sf;

    if (ctrl == NULL)
    {
        return false;
    }

    if (ctrl->cutover_state == SCHED_CUTOVER_STAGED)
    {
        if (ctrl->is_quorum_coordinator)
        {
            abort_sf = (uint32_t)(ctrl->act_sf - SCHED_READY_LEAD_SF);
            if (TIME_AFTER_EQ(now_sf, abort_sf)
                && ((ctrl->received_ready_mask & ctrl->expected_ready_mask)
                    != ctrl->expected_ready_mask))
            {
                abort_staged_cutover(ctrl);
            }
        }
        else
        {
            if (TIME_AFTER_EQ(now_sf, ctrl->act_sf))
            {
                abort_staged_cutover(ctrl);
            }
        }
        return false;
    }

    if (ctrl->cutover_state == SCHED_CUTOVER_COMMITTED)
    {
        if (TIME_AFTER_EQ(now_sf, ctrl->act_sf))
        {
            ctrl->active = ctrl->backup;
            ctrl->backup.valid = false;
            ctrl->lease_until_sf = ctrl->backup_lease_until_sf;
            ctrl->expected_ready_mask = 0U;
            ctrl->received_ready_mask = 0U;
            ctrl->is_quorum_coordinator = false;
            ctrl->lease_valid = true;
            ctrl->version_mismatch_muted = false;
            ctrl->cutover_state = SCHED_CUTOVER_IDLE;
            if (ctrl->cutover_commit_count < UINT16_MAX)
            {
                ctrl->cutover_commit_count = (uint16_t)(
                    ctrl->cutover_commit_count + 1U);
            }
            ctrl->recompute_needed = false;
            ctrl->recompute_reason = SCHED_RECOMPUTE_NONE;
            return true;
        }
        return false;
    }

    return false;
}

bool sched_ctrl_tx_permitted(const sched_cutover_ctrl_t *ctrl,
                             uint32_t now_sf,
                             uint8_t *out_sched_ver)
{
    if ((ctrl != NULL)
        && ctrl->active.valid
        && ctrl->lease_valid
        && (!ctrl->version_mismatch_muted)
        && (TIME_DIFF(ctrl->lease_until_sf, now_sf) >= 0))
    {
        if (out_sched_ver != NULL)
        {
            *out_sched_ver = ctrl->active.sched_ver;
        }
        return true;
    }

    return false;
}

bool sched_ctrl_on_rx_sched_ver(sched_cutover_ctrl_t *ctrl,
                                uint8_t rx_sched_ver)
{
    if ((ctrl == NULL) || (!ctrl->active.valid))
    {
        return false;
    }

    if (rx_sched_ver == ctrl->active.sched_ver)
    {
        return true;
    }

    ctrl->lease_valid = false;
    ctrl->version_mismatch_muted = true;
    return false;
}
