#include "sensor_fsm.h"

#include <string.h>

#include "time_wrap.h"

/* 无未定义行为地从 tick 减去有符号相位误差（支持 INT32_MIN）。 */
static uint32_t apply_phase_offset(uint32_t tick, int32_t phase_err)
{
    if (phase_err >= 0)
    {
        return tick - (uint32_t)phase_err;
    }

    return tick + (0U - (uint32_t)phase_err);
}

/* 计算第 attempt 次（1..2）L2 重传唤醒戳，叠加对应比例频偏前馈。 */
static uint32_t calc_l2_retry_wake_tick(const sensor_fsm_t *fsm,
                                        uint8_t attempt)
{
    int32_t l2_drift;
    uint32_t l2_sf_start;

    l2_drift = (fsm->drift_ticks_per_cycle * (int32_t)attempt) /
               (int32_t)PROTO_SUPERFRAMES_PER_CYCLE;
    l2_sf_start = fsm->nominal_l1_sf_anchor_tick +
                  ((uint32_t)attempt * SENSOR_SUPERFRAME_TICKS);
    l2_sf_start = apply_phase_offset(l2_sf_start, l2_drift);
    return l2_sf_start + SENSOR_L2_TX_OFFSET_TICKS;
}

/* 清除最强候选信标及其年龄追踪状态。 */
static void clear_best_bcn(sensor_fsm_t *fsm)
{
    fsm->best_bcn.valid = false;
    fsm->best_bcn.rssi_dbm = INT8_MIN;
    fsm->best_bcn_age_ms = 0U;
    fsm->best_bcn_last_tick = 0U;
}

/*
 * 增量推进候选信标累计年龄（ms，饱和累加，保留不足 1 ms 的 tick 余数）。
 * 即使弱取能导致扫描总耗时跨越 32 位 RAT 半量程，也能准确判定信标过期。
 */
static void advance_bcn_age(sensor_fsm_t *fsm, uint32_t now_rat_tick)
{
    uint32_t delta_ms;

    if (!fsm->best_bcn.valid)
    {
        return;
    }

    if (TIME_BEFORE(now_rat_tick, fsm->best_bcn_last_tick))
    {
        return;
    }

    delta_ms = TIME_ELAPSED(now_rat_tick, fsm->best_bcn_last_tick) /
               SENSOR_RAT_TICKS_PER_MS;
    if (delta_ms > (UINT32_MAX - fsm->best_bcn_age_ms))
    {
        fsm->best_bcn_age_ms = UINT32_MAX;
    }
    else
    {
        fsm->best_bcn_age_ms += delta_ms;
    }

    fsm->best_bcn_last_tick += delta_ms * SENSOR_RAT_TICKS_PER_MS;
}

/* 判断候选信标是否缺失或已超过安全时效上限。 */
static bool bcn_is_stale(const sensor_fsm_t *fsm)
{
    return (!fsm->best_bcn.valid) ||
           (fsm->best_bcn_age_ms > SENSOR_BCN_MAX_AGE_MS);
}

/* 扫描失败回退休眠时附加半段相位抖动，打破模 1000 ms 锁相。 */
static uint32_t scan_fail_dither_ticks(const sensor_fsm_t *fsm)
{
    return ((uint32_t)(fsm->cfg.sniff_window_ms / 2U) *
            SENSOR_RAT_TICKS_PER_MS);
}

void sensor_fsm_config_init(sensor_fsm_config_t *cfg, uint16_t sensor_id)
{
    if (cfg == NULL)
    {
        return;
    }

    cfg->sensor_id = sensor_id;
    cfg->vin_min_uv = SENSOR_VIN_MIN_UV_DEFAULT;
    cfg->steady_min_uv = SENSOR_STEADY_MIN_UV;
    cfg->sniff_window_ms = SENSOR_SNIFF_WIN_QUARTER_MS;
    cfg->max_missed_rounds = SENSOR_MAX_MISSED_ROUNDS;
}

bool sensor_fsm_init(sensor_fsm_t *fsm,
                     const sensor_fsm_config_t *cfg,
                     uint32_t now_rat_tick)
{
    if ((fsm == NULL) || (cfg == NULL))
    {
        return false;
    }

    if ((cfg->sniff_window_ms != SENSOR_SNIFF_WIN_QUARTER_MS) &&
        (cfg->sniff_window_ms != SENSOR_SNIFF_WIN_HALF_MS))
    {
        return false;
    }

    if (cfg->max_missed_rounds < 1U)
    {
        return false;
    }

    if (cfg->steady_min_uv > cfg->vin_min_uv)
    {
        return false;
    }

    (void)memset(fsm, 0, sizeof(*fsm));
    fsm->cfg = *cfg;
    fsm->state = SENSOR_FSM_CHARGE_WAIT;
    fsm->next_wake_tick = now_rat_tick;
    fsm->scan_segments_per_ch = (uint8_t)(1000U / cfg->sniff_window_ms);
    fsm->best_bcn.rssi_dbm = INT8_MIN;

    return true;
}

bool sensor_fsm_restore_binding(sensor_fsm_t *fsm,
                                const sensor_binding_t *binding,
                                uint32_t now_rat_tick)
{
    uint8_t expected_sf_nom;
    uint8_t expected_ch;

    if ((fsm == NULL) || (binding == NULL) || (!binding->valid))
    {
        return false;
    }

    if (binding->slot_id >= PROTO_MAX_SENSORS_PER_AREA)
    {
        return false;
    }

    expected_sf_nom = proto_local_sf_nom(binding->area_id, binding->slot_id);
    expected_ch = proto_local_channel(binding->area_id);
    if ((binding->sf_nom != expected_sf_nom) ||
        (binding->local_ch != expected_ch))
    {
        return false;
    }

    fsm->binding = *binding;
    fsm->state = SENSOR_FSM_STEADY_L1;
    fsm->missed_rounds = 0U;
    fsm->l2_retry_attempt = 0U;
    fsm->has_cached_sample = false;
    fsm->recharge_pending = false;
    fsm->rejoin_pending = false;
    clear_best_bcn(fsm);
    fsm->phase_locked = false;
    fsm->drift_ticks_per_cycle = 0;
    fsm->nominal_l1_sf_anchor_tick = now_rat_tick - SENSOR_L1_TX_OFFSET_TICKS;
    fsm->next_wake_tick = now_rat_tick;

    return true;
}

sensor_fsm_state_t sensor_fsm_get_state(const sensor_fsm_t *fsm)
{
    if (fsm == NULL)
    {
        return SENSOR_FSM_CHARGE_WAIT;
    }

    return fsm->state;
}

bool sensor_fsm_get_binding(const sensor_fsm_t *fsm,
                            sensor_binding_t *binding)
{
    if ((fsm == NULL) || (binding == NULL) || (!fsm->binding.valid))
    {
        return false;
    }

    *binding = fsm->binding;
    return true;
}

bool sensor_fsm_step(sensor_fsm_t *fsm,
                     uint32_t now_rat_tick,
                     uint32_t supply_uv,
                     sensor_fsm_action_t *action)
{
    uint32_t sf_start;
    uint32_t min_offset_ticks;
    uint32_t elapsed_ticks;
    uint32_t extra_sf;
    uint32_t target;
    proto_join_req_t req;
    size_t tx_len;

    if ((fsm == NULL) || (action == NULL))
    {
        return false;
    }

    (void)memset(action, 0, sizeof(*action));
    advance_bcn_age(fsm, now_rat_tick);

    if (fsm->state == SENSOR_FSM_CHARGE_WAIT)
    {
        if (TIME_BEFORE(now_rat_tick, fsm->next_wake_tick))
        {
            action->type = SENSOR_ACT_SLEEP;
            action->wake_rat_tick = fsm->next_wake_tick;
            return true;
        }

        if (supply_uv < fsm->cfg.vin_min_uv)
        {
            fsm->next_wake_tick = now_rat_tick + SENSOR_RECHARGE_SLEEP_TICKS;
            action->type = SENSOR_ACT_SLEEP;
            action->wake_rat_tick = fsm->next_wake_tick;
            return true;
        }

        fsm->state = SENSOR_FSM_SCAN_BCN;
        fsm->scan_ch_idx = 0U;
        fsm->scan_seg_idx = 0U;
        clear_best_bcn(fsm);
        fsm->recharge_pending = false;
    }

    if (fsm->state == SENSOR_FSM_SCAN_BCN)
    {
        if (TIME_BEFORE(now_rat_tick, fsm->next_wake_tick))
        {
            action->type = SENSOR_ACT_SLEEP;
            action->wake_rat_tick = fsm->next_wake_tick;
            return true;
        }

        fsm->recharge_pending = false;

        if (fsm->scan_ch_idx >= PROTO_CHANNEL_COUNT)
        {
            if (fsm->best_bcn.valid && (!bcn_is_stale(fsm)))
            {
                fsm->state = SENSOR_FSM_JOINING;
                fsm->join_attempts = 0U;
                sf_start = fsm->best_bcn.rx_sfd_rat_tick -
                           SENSOR_L0_BCN_SFD_OFFSET_TICKS;
                min_offset_ticks = ((uint32_t)fsm->best_bcn.free_l2_offset *
                                    SENSOR_SUPERFRAME_TICKS) +
                                   SENSOR_L2_TX_OFFSET_TICKS;
                if (TIME_BEFORE(now_rat_tick, sf_start))
                {
                    target = sf_start + min_offset_ticks;
                }
                else
                {
                    elapsed_ticks = TIME_ELAPSED(now_rat_tick, sf_start);
                    if (elapsed_ticks <= min_offset_ticks)
                    {
                        target = sf_start + min_offset_ticks;
                    }
                    else
                    {
                        extra_sf = ((elapsed_ticks - min_offset_ticks) +
                                    (SENSOR_SUPERFRAME_TICKS - 1U)) /
                                   SENSOR_SUPERFRAME_TICKS;
                        target = sf_start + min_offset_ticks +
                                 (extra_sf * SENSOR_SUPERFRAME_TICKS);
                    }
                }

                fsm->next_wake_tick = target;
                if (TIME_BEFORE(now_rat_tick, target))
                {
                    action->type = SENSOR_ACT_SLEEP;
                    action->wake_rat_tick = target;
                    return true;
                }
            }
            else
            {
                clear_best_bcn(fsm);
                fsm->state = SENSOR_FSM_CHARGE_WAIT;
                fsm->next_wake_tick = now_rat_tick +
                                      SENSOR_RECHARGE_SLEEP_TICKS +
                                      scan_fail_dither_ticks(fsm);
                action->type = SENSOR_ACT_SLEEP;
                action->wake_rat_tick = fsm->next_wake_tick;
                return true;
            }
        }
        else
        {
            if (supply_uv < fsm->cfg.vin_min_uv)
            {
                fsm->next_wake_tick = now_rat_tick +
                                      SENSOR_RECHARGE_SLEEP_TICKS;
                action->type = SENSOR_ACT_SLEEP;
                action->wake_rat_tick = fsm->next_wake_tick;
                return true;
            }

            action->type = SENSOR_ACT_SNIFF_BCN;
            action->channel = fsm->scan_ch_idx;
            action->rx_window_ms = (uint16_t)(fsm->cfg.sniff_window_ms +
                                              SENSOR_SNIFF_OVERLAP_MS);
            action->wake_rat_tick = now_rat_tick;

            fsm->scan_seg_idx++;
            if (fsm->scan_seg_idx >= fsm->scan_segments_per_ch)
            {
                fsm->scan_seg_idx = 0U;
                fsm->scan_ch_idx++;
            }

            /*
             * 嗅探窗加 15 ms 重叠覆盖 10.88 ms 信标跨界盲区，步进仍按
             * 10 s + win_ms（mod 1000 ms）滑移相位，覆盖完整 1 s 超帧。
             */
            fsm->recharge_pending = true;
            fsm->next_wake_tick = now_rat_tick +
                                  ((uint32_t)fsm->cfg.sniff_window_ms *
                                   SENSOR_RAT_TICKS_PER_MS) +
                                  SENSOR_RECHARGE_SLEEP_TICKS;
            return true;
        }
    }

    if (fsm->state == SENSOR_FSM_JOINING)
    {
        if (TIME_BEFORE(now_rat_tick, fsm->next_wake_tick))
        {
            action->type = SENSOR_ACT_SLEEP;
            action->wake_rat_tick = fsm->next_wake_tick;
            return true;
        }

        if (bcn_is_stale(fsm))
        {
            clear_best_bcn(fsm);
            fsm->state = SENSOR_FSM_CHARGE_WAIT;
            fsm->next_wake_tick = now_rat_tick +
                                  SENSOR_RECHARGE_SLEEP_TICKS +
                                  scan_fail_dither_ticks(fsm);
            action->type = SENSOR_ACT_SLEEP;
            action->wake_rat_tick = fsm->next_wake_tick;
            return true;
        }

        if (supply_uv < fsm->cfg.vin_min_uv)
        {
            fsm->next_wake_tick = now_rat_tick + SENSOR_RECHARGE_SLEEP_TICKS;
            action->type = SENSOR_ACT_SLEEP;
            action->wake_rat_tick = fsm->next_wake_tick;
            return true;
        }

        if (fsm->join_attempts >= SENSOR_JOIN_MAX_ATTEMPTS)
        {
            clear_best_bcn(fsm);
            fsm->state = SENSOR_FSM_CHARGE_WAIT;
            fsm->next_wake_tick = now_rat_tick + SENSOR_RECHARGE_SLEEP_TICKS;
            action->type = SENSOR_ACT_SLEEP;
            action->wake_rat_tick = fsm->next_wake_tick;
            return true;
        }

        req.is_rejoin = fsm->rejoin_pending;
        req.target_area_id = fsm->best_bcn.area_id;
        req.sensor_id = fsm->cfg.sensor_id;
        tx_len = proto_encode_join_req(&req,
                                       action->tx_buf,
                                       SENSOR_TX_BUF_MAX);
        if (tx_len != PROTO_JOIN_REQ_LEN)
        {
            return false;
        }

        action->type = SENSOR_ACT_TX_JOIN_REQ;
        action->channel = fsm->best_bcn.channel;
        action->rx_window_ms = SENSOR_L2_RX_WINDOW_MS;
        action->wake_rat_tick = now_rat_tick;
        action->tx_len = (uint8_t)tx_len;

        fsm->join_attempts++;
        fsm->next_wake_tick = now_rat_tick + SENSOR_SUPERFRAME_TICKS;
        return true;
    }

    if ((fsm->state == SENSOR_FSM_STEADY_L1) ||
        (fsm->state == SENSOR_FSM_RETRY_L2))
    {
        if (!fsm->binding.valid)
        {
            fsm->phase_locked = false;
            fsm->drift_ticks_per_cycle = 0;
            fsm->state = SENSOR_FSM_CHARGE_WAIT;
            fsm->next_wake_tick = now_rat_tick;
            action->type = SENSOR_ACT_SLEEP;
            action->wake_rat_tick = fsm->next_wake_tick;
            return true;
        }

        if (TIME_BEFORE(now_rat_tick, fsm->next_wake_tick))
        {
            action->type = SENSOR_ACT_SLEEP;
            action->wake_rat_tick = fsm->next_wake_tick;
            return true;
        }

        /* 稳态欠压保护：跳过本轮发送但保留配对绑定与超帧相位节拍。 */
        if (supply_uv < fsm->cfg.steady_min_uv)
        {
            /* 本轮已发射过 L1 或已有缓存采样时必须递增 seq12 防去重丢包。 */
            if ((fsm->state == SENSOR_FSM_RETRY_L2) || fsm->has_cached_sample)
            {
                fsm->seq12 = (uint16_t)((fsm->seq12 + 1U) & PROTO_SEQ12_MASK);
            }

            fsm->nominal_l1_sf_anchor_tick = apply_phase_offset(
                fsm->nominal_l1_sf_anchor_tick + SENSOR_CYCLE_TICKS,
                fsm->drift_ticks_per_cycle);
            fsm->next_wake_tick = fsm->nominal_l1_sf_anchor_tick +
                                  SENSOR_L1_TX_OFFSET_TICKS;
            fsm->state = SENSOR_FSM_STEADY_L1;
            fsm->l2_retry_attempt = 0U;
            fsm->has_cached_sample = false;
            fsm->phase_locked = false;
            action->type = SENSOR_ACT_SLEEP;
            action->wake_rat_tick = fsm->next_wake_tick;
            return true;
        }

        action->type = SENSOR_ACT_SAMPLE_AND_TX_DATA;
        action->channel = fsm->binding.local_ch;
        action->rx_window_ms = SENSOR_L2_RX_WINDOW_MS;
        action->wake_rat_tick = now_rat_tick;
        action->need_sample = (fsm->state == SENSOR_FSM_STEADY_L1) ||
                              (!fsm->has_cached_sample);

        if (fsm->has_cached_sample)
        {
            tx_len = sensor_fsm_build_s_data(fsm,
                                             action->tx_buf,
                                             SENSOR_TX_BUF_MAX);
            if (tx_len != PROTO_S_DATA_LEN)
            {
                return false;
            }

            action->tx_len = (uint8_t)tx_len;
        }

        return true;
    }

    action->type = SENSOR_ACT_SLEEP;
    action->wake_rat_tick = fsm->next_wake_tick;
    return true;
}

bool sensor_fsm_on_bcn_rx(sensor_fsm_t *fsm,
                          const proto_area_bcn_t *bcn,
                          int8_t rssi_dbm,
                          uint32_t rx_sfd_rat_tick)
{
    if ((fsm == NULL) || (bcn == NULL) || (fsm->state != SENSOR_FSM_SCAN_BCN))
    {
        return false;
    }

    if (!bcn->join_permit)
    {
        return false;
    }

    if ((bcn->occupied_mask & PROTO_OCCUPIED_MASK_ALL) ==
        PROTO_OCCUPIED_MASK_ALL)
    {
        return false;
    }

    if ((!fsm->best_bcn.valid) || (rssi_dbm > fsm->best_bcn.rssi_dbm))
    {
        fsm->best_bcn.valid = true;
        fsm->best_bcn.area_id = bcn->area_id;
        fsm->best_bcn.sf_idx_epoch = bcn->sf_idx_epoch;
        fsm->best_bcn.channel = proto_local_channel(bcn->area_id);
        fsm->best_bcn.free_l2_offset = bcn->free_l2_offset;
        fsm->best_bcn.rssi_dbm = rssi_dbm;
        fsm->best_bcn.rx_sfd_rat_tick = rx_sfd_rat_tick;
        fsm->best_bcn_age_ms = 0U;
        fsm->best_bcn_last_tick = rx_sfd_rat_tick;
    }

    return true;
}

bool sensor_fsm_on_join_rsp(sensor_fsm_t *fsm,
                            const proto_join_rsp_t *rsp,
                            uint32_t rx_sfd_rat_tick)
{
    uint32_t bcn_sf_start;
    uint32_t elapsed_sf;
    uint8_t cur_sf_mod;
    uint8_t delta_sf;
    uint32_t cur_sf_start_aligned;

    if ((fsm == NULL) || (rsp == NULL) ||
        (fsm->state != SENSOR_FSM_JOINING) || (!fsm->best_bcn.valid))
    {
        return false;
    }

    advance_bcn_age(fsm, rx_sfd_rat_tick);
    if (bcn_is_stale(fsm))
    {
        clear_best_bcn(fsm);
        fsm->state = SENSOR_FSM_CHARGE_WAIT;
        fsm->next_wake_tick = rx_sfd_rat_tick +
                              SENSOR_RECHARGE_SLEEP_TICKS +
                              scan_fail_dither_ticks(fsm);
        return false;
    }

    if ((rsp->sensor_id != fsm->cfg.sensor_id) ||
        (rsp->area_id != fsm->best_bcn.area_id))
    {
        return false;
    }

    if (!rsp->accepted)
    {
        clear_best_bcn(fsm);
        fsm->state = SENSOR_FSM_CHARGE_WAIT;
        fsm->next_wake_tick = rx_sfd_rat_tick + SENSOR_RECHARGE_SLEEP_TICKS;
        return false;
    }

    if (rsp->slot_id >= PROTO_MAX_SENSORS_PER_AREA)
    {
        return false;
    }

    if ((rsp->sf_nom != proto_local_sf_nom(rsp->area_id, rsp->slot_id)) ||
        (rsp->local_ch != proto_local_channel(rsp->area_id)))
    {
        return false;
    }

    fsm->binding.area_id = rsp->area_id;
    fsm->binding.slot_id = rsp->slot_id;
    fsm->binding.sf_nom = rsp->sf_nom;
    fsm->binding.local_ch = rsp->local_ch;
    fsm->binding.valid = true;

    bcn_sf_start = fsm->best_bcn.rx_sfd_rat_tick -
                   SENSOR_L0_BCN_SFD_OFFSET_TICKS;
    elapsed_sf = TIME_ELAPSED(rx_sfd_rat_tick, bcn_sf_start) /
                 SENSOR_SUPERFRAME_TICKS;
    cur_sf_mod = (uint8_t)(((uint32_t)fsm->best_bcn.sf_idx_epoch +
                            elapsed_sf) % PROTO_SUPERFRAMES_PER_CYCLE);
    if (rsp->sf_nom > cur_sf_mod)
    {
        delta_sf = (uint8_t)(rsp->sf_nom - cur_sf_mod);
    }
    else
    {
        delta_sf = (uint8_t)(PROTO_SUPERFRAMES_PER_CYCLE +
                             rsp->sf_nom - cur_sf_mod);
    }

    cur_sf_start_aligned = apply_phase_offset(
        bcn_sf_start + (elapsed_sf * SENSOR_SUPERFRAME_TICKS),
        (int32_t)rsp->phase_err_ticks);
    fsm->nominal_l1_sf_anchor_tick =
        cur_sf_start_aligned + ((uint32_t)delta_sf * SENSOR_SUPERFRAME_TICKS);
    fsm->next_wake_tick = fsm->nominal_l1_sf_anchor_tick +
                          SENSOR_L1_TX_OFFSET_TICKS;

    fsm->missed_rounds = 0U;
    fsm->l2_retry_attempt = 0U;
    fsm->recharge_pending = false;
    fsm->rejoin_pending = false;
    clear_best_bcn(fsm);
    fsm->phase_locked = false;
    fsm->drift_ticks_per_cycle = 0;
    fsm->has_cached_sample = false;
    fsm->state = SENSOR_FSM_STEADY_L1;

    return true;
}

bool sensor_fsm_set_measurement(sensor_fsm_t *fsm,
                                int16_t temp_centi_c,
                                uint16_t hum_centi_pct)
{
    if (fsm == NULL)
    {
        return false;
    }

    fsm->cached_temp_centi_c = temp_centi_c;
    fsm->cached_hum_centi_pct = hum_centi_pct;
    fsm->has_cached_sample = true;
    return true;
}

size_t sensor_fsm_build_s_data(const sensor_fsm_t *fsm,
                               uint8_t *buf,
                               size_t max_len)
{
    proto_s_data_t frame;

    if ((fsm == NULL) || (buf == NULL) || (max_len < PROTO_S_DATA_LEN))
    {
        return 0U;
    }

    if ((!fsm->binding.valid) || (!fsm->has_cached_sample))
    {
        return 0U;
    }

    frame.slot_id = fsm->binding.slot_id;
    frame.is_l2_retry = (fsm->state == SENSOR_FSM_RETRY_L2);
    frame.record.area_id = fsm->binding.area_id;
    frame.record.sensor_id = fsm->cfg.sensor_id;
    frame.record.temp_centi_c = fsm->cached_temp_centi_c;
    frame.record.hum_centi_pct = fsm->cached_hum_centi_pct;
    frame.record.seq12 = (uint16_t)(fsm->seq12 & PROTO_SEQ12_MASK);
    frame.record.age4 = 0U;

    return proto_encode_s_data(&frame, buf, max_len);
}

bool sensor_fsm_on_s_ack(sensor_fsm_t *fsm,
                         const proto_s_ack_t *ack,
                         uint32_t now_rat_tick)
{
    int32_t err;
    int32_t err_for_drift;
    int32_t new_drift;
    uint32_t next_anchor;
    bool is_saturated;

    if ((fsm == NULL) || (ack == NULL) || (!fsm->binding.valid))
    {
        return false;
    }

    if ((fsm->state != SENSOR_FSM_STEADY_L1) &&
        (fsm->state != SENSOR_FSM_RETRY_L2))
    {
        return false;
    }

    if ((ack->slot_id != fsm->binding.slot_id) ||
        (ack->echo_seq_low != (uint8_t)(fsm->seq12 & 0xFFU)))
    {
        return false;
    }

    if (ack->rejoin_req)
    {
        fsm->binding.valid = false;
        fsm->rejoin_pending = true;
        clear_best_bcn(fsm);
        fsm->has_cached_sample = false;
        fsm->phase_locked = false;
        fsm->drift_ticks_per_cycle = 0;
        fsm->state = SENSOR_FSM_CHARGE_WAIT;
        fsm->next_wake_tick = now_rat_tick + SENSOR_RECHARGE_SLEEP_TICKS;
        return true;
    }

    err = (int32_t)ack->phase_err_ticks;
    is_saturated = (ack->phase_err_ticks == INT16_MIN) ||
                   (ack->phase_err_ticks == INT16_MAX);
    if (is_saturated)
    {
        /* 饱和相偏不代表真实频偏步长，冻结积分并要求重新暖启动。 */
        fsm->phase_locked = false;
    }
    else if (!fsm->phase_locked)
    {
        /* 冷启动或失锁后首帧仅做比例对齐，不将静态初相偏计入频偏积分。 */
        fsm->phase_locked = true;
    }
    else
    {
        /* 对非饱和相偏限幅积分，防止大频偏超出阈值时闭环死锁。 */
        err_for_drift = err;
        if (err_for_drift > SENSOR_DRIFT_UPDATE_MAX_ERR)
        {
            err_for_drift = SENSOR_DRIFT_UPDATE_MAX_ERR;
        }
        else if (err_for_drift < -SENSOR_DRIFT_UPDATE_MAX_ERR)
        {
            err_for_drift = -SENSOR_DRIFT_UPDATE_MAX_ERR;
        }

        new_drift = fsm->drift_ticks_per_cycle + (err_for_drift / 2);
        if (new_drift > SENSOR_DRIFT_CLAMP_TICKS)
        {
            new_drift = SENSOR_DRIFT_CLAMP_TICKS;
        }
        else if (new_drift < -SENSOR_DRIFT_CLAMP_TICKS)
        {
            new_drift = -SENSOR_DRIFT_CLAMP_TICKS;
        }
        fsm->drift_ticks_per_cycle = new_drift;
    }

    next_anchor = fsm->nominal_l1_sf_anchor_tick + SENSOR_CYCLE_TICKS;
    next_anchor = apply_phase_offset(next_anchor, err);
    next_anchor = apply_phase_offset(next_anchor, fsm->drift_ticks_per_cycle);
    fsm->nominal_l1_sf_anchor_tick = next_anchor;
    fsm->next_wake_tick = next_anchor + SENSOR_L1_TX_OFFSET_TICKS;

    fsm->missed_rounds = 0U;
    fsm->l2_retry_attempt = 0U;
    fsm->has_cached_sample = false;
    fsm->seq12 = (uint16_t)((fsm->seq12 + 1U) & PROTO_SEQ12_MASK);
    fsm->state = SENSOR_FSM_STEADY_L1;

    return true;
}

void sensor_fsm_on_tx_timeout(sensor_fsm_t *fsm, uint32_t now_rat_tick)
{
    if (fsm == NULL)
    {
        return;
    }

    if (fsm->state == SENSOR_FSM_JOINING)
    {
        if (fsm->join_attempts >= SENSOR_JOIN_MAX_ATTEMPTS)
        {
            clear_best_bcn(fsm);
            fsm->state = SENSOR_FSM_CHARGE_WAIT;
            fsm->next_wake_tick = now_rat_tick + SENSOR_RECHARGE_SLEEP_TICKS;
        }
    }
    else if (fsm->state == SENSOR_FSM_STEADY_L1)
    {
        /* 保留当前 seq12 与缓存采样值，转入 +1 超帧 L2 局部重传。 */
        fsm->state = SENSOR_FSM_RETRY_L2;
        fsm->l2_retry_attempt = 1U;
        fsm->next_wake_tick = calc_l2_retry_wake_tick(fsm,
                                                      fsm->l2_retry_attempt);
    }
    else if (fsm->state == SENSOR_FSM_RETRY_L2)
    {
        if (fsm->l2_retry_attempt < PROTO_L2_MAX_ATTEMPTS)
        {
            fsm->l2_retry_attempt++;
            fsm->next_wake_tick = calc_l2_retry_wake_tick(
                fsm,
                fsm->l2_retry_attempt);
        }
        else
        {
            fsm->missed_rounds++;
            fsm->l2_retry_attempt = 0U;
            fsm->has_cached_sample = false;
            fsm->phase_locked = false;
            fsm->seq12 = (uint16_t)((fsm->seq12 + 1U) & PROTO_SEQ12_MASK);

            if (fsm->missed_rounds >= fsm->cfg.max_missed_rounds)
            {
                fsm->binding.valid = false;
                fsm->rejoin_pending = true;
                clear_best_bcn(fsm);
                fsm->drift_ticks_per_cycle = 0;
                fsm->state = SENSOR_FSM_CHARGE_WAIT;
                fsm->next_wake_tick = now_rat_tick;
            }
            else
            {
                fsm->nominal_l1_sf_anchor_tick = apply_phase_offset(
                    fsm->nominal_l1_sf_anchor_tick + SENSOR_CYCLE_TICKS,
                    fsm->drift_ticks_per_cycle);
                fsm->next_wake_tick = fsm->nominal_l1_sf_anchor_tick +
                                      SENSOR_L1_TX_OFFSET_TICKS;
                fsm->state = SENSOR_FSM_STEADY_L1;
            }
        }
    }
    else
    {
        /* CHARGE_WAIT 与 SCAN_BCN 态无发送超时动作。 */
    }
}
