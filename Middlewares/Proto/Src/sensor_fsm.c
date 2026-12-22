#include "sensor_fsm.h"

#include <string.h>

void sensor_fsm_config_init(sensor_fsm_config_t *cfg, uint16_t sensor_id)
{
    if (cfg == NULL)
    {
        return;
    }

    cfg->sensor_id = sensor_id;
    cfg->vin_min_uv = SENSOR_VIN_MIN_UV_DEFAULT;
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
    fsm->recharge_pending = false;
    fsm->drift_ticks_per_cycle = 0;
    fsm->nominal_l1_sf_anchor_tick = now_rat_tick;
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
