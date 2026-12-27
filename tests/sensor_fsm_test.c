#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sensor_fsm.h"
#include "time_wrap.h"

static void check(bool condition, const char *message)
{
    if (!condition)
    {
        fprintf(stderr, "FAIL: %s\n", message);
        exit(EXIT_FAILURE);
    }
}

static void test_init_and_restore_validation(void)
{
    sensor_fsm_config_t cfg;
    sensor_fsm_t fsm;
    sensor_binding_t binding;
    sensor_binding_t out_binding;

    sensor_fsm_config_init(NULL, 0x1001U);
    sensor_fsm_config_init(&cfg, 0x1001U);
    check(SENSOR_L0_BCN_SFD_OFFSET_TICKS == 36160U,
          "L0 beacon SFD offset is 36160 ticks (+9.04 ms)");
    check(cfg.sensor_id == 0x1001U, "config_init sensor_id");
    check(cfg.vin_min_uv == SENSOR_VIN_MIN_UV_DEFAULT, "config_init vin_min");
    check(cfg.steady_min_uv == SENSOR_STEADY_MIN_UV,
          "config_init steady_min_uv");
    check(cfg.sniff_window_ms == SENSOR_SNIFF_WIN_QUARTER_MS,
          "config_init sniff window");
    check(cfg.max_missed_rounds == SENSOR_MAX_MISSED_ROUNDS,
          "config_init max_missed_rounds");

    check(!sensor_fsm_init(NULL, &cfg, 0U), "init rejects NULL fsm");
    check(!sensor_fsm_init(&fsm, NULL, 0U), "init rejects NULL cfg");

    cfg.sniff_window_ms = 100U;
    check(!sensor_fsm_init(&fsm, &cfg, 0U), "init rejects 100 ms sniff win");

    cfg.sniff_window_ms = SENSOR_SNIFF_WIN_QUARTER_MS;
    cfg.max_missed_rounds = 0U;
    check(!sensor_fsm_init(&fsm, &cfg, 0U), "init rejects max_missed=0");

    cfg.max_missed_rounds = SENSOR_MAX_MISSED_ROUNDS;
    cfg.steady_min_uv = cfg.vin_min_uv + 1U;
    check(!sensor_fsm_init(&fsm, &cfg, 0U),
          "init rejects steady_min_uv > vin_min_uv");

    cfg.steady_min_uv = SENSOR_STEADY_MIN_UV;
    check(sensor_fsm_init(&fsm, &cfg, 5000U), "init succeeds");
    check(!fsm.phase_locked, "init clears phase_locked");
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_CHARGE_WAIT,
          "init starts in CHARGE_WAIT");
    check(sensor_fsm_get_state(NULL) == SENSOR_FSM_CHARGE_WAIT,
          "get_state(NULL) returns CHARGE_WAIT");
    check(!sensor_fsm_get_binding(&fsm, &out_binding),
          "get_binding false before join/restore");
    check(!sensor_fsm_get_binding(NULL, &out_binding),
          "get_binding NULL fsm");
    check(!sensor_fsm_get_binding(&fsm, NULL),
          "get_binding NULL out");

    (void)memset(&binding, 0, sizeof(binding));
    binding.area_id = 2U;
    binding.slot_id = 4U;
    binding.sf_nom = proto_local_sf_nom(binding.area_id, binding.slot_id);
    binding.local_ch = proto_local_channel(binding.area_id);
    binding.valid = true;

    binding.valid = false;
    check(!sensor_fsm_restore_binding(&fsm, &binding, 10000U),
          "restore rejects valid=false");
    binding.valid = true;

    binding.slot_id = PROTO_MAX_SENSORS_PER_AREA;
    check(!sensor_fsm_restore_binding(&fsm, &binding, 10000U),
          "restore rejects slot_id >= 9");
    binding.slot_id = 4U;

    binding.sf_nom = (uint8_t)((binding.sf_nom + 1U) %
                               PROTO_SUPERFRAMES_PER_CYCLE);
    check(!sensor_fsm_restore_binding(&fsm, &binding, 10000U),
          "restore rejects mismatched sf_nom");
    binding.sf_nom = proto_local_sf_nom(binding.area_id, binding.slot_id);

    binding.local_ch = (uint8_t)((binding.local_ch + 1U) %
                                 PROTO_CHANNEL_COUNT);
    check(!sensor_fsm_restore_binding(&fsm, &binding, 10000U),
          "restore rejects mismatched local_ch");
    binding.local_ch = proto_local_channel(binding.area_id);

    check(sensor_fsm_restore_binding(&fsm, &binding, 10000U),
          "restore accepts valid binding");
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_STEADY_L1,
          "restore enters STEADY_L1");
    check(sensor_fsm_get_binding(&fsm, &out_binding),
          "get_binding succeeds after restore");
    check(out_binding.area_id == 2U && out_binding.slot_id == 4U &&
          out_binding.sf_nom == binding.sf_nom &&
          out_binding.local_ch == binding.local_ch &&
          out_binding.valid,
          "restored binding fields match");
    check(fsm.nominal_l1_sf_anchor_tick ==
          (uint32_t)(10000U - SENSOR_L1_TX_OFFSET_TICKS),
          "restore sets anchor tick");
    check(fsm.next_wake_tick == 10000U,
          "restore sets next_wake_tick");
    check(!fsm.phase_locked, "restore clears phase_locked");
}

static void test_scenario1_power_gating(void)
{
    sensor_fsm_config_t cfg;
    sensor_fsm_t fsm;
    sensor_fsm_action_t act;
    uint32_t now = 100000U;
    uint32_t i;

    sensor_fsm_config_init(&cfg, 0x2001U);
    check(sensor_fsm_init(&fsm, &cfg, now), "s1 init");
    check(!sensor_fsm_step(NULL, now, 4500000U, &act), "s1 NULL fsm");
    check(!sensor_fsm_step(&fsm, now, 4500000U, NULL), "s1 NULL action");

    for (i = 0U; i < 4U; i++)
    {
        check(sensor_fsm_step(&fsm, now, 4499999U, &act), "s1 low-V step");
        check(act.type == SENSOR_ACT_SLEEP, "s1 never fires RF below 4.5 V");
        check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_CHARGE_WAIT,
              "s1 stays in CHARGE_WAIT");
        check(TIME_ELAPSED(act.wake_rat_tick, now) ==
              SENSOR_RECHARGE_SLEEP_TICKS,
              "s1 sleeps 10 s recharge");

        /* 模拟提前唤醒仍返回休眠直至 next_wake_tick。 */
        check(sensor_fsm_step(&fsm, now + 1000U, 4600000U, &act),
              "s1 early wake step");
        check(act.type == SENSOR_ACT_SLEEP, "s1 waits until scheduled wake");
        now = act.wake_rat_tick;
    }

    check(sensor_fsm_step(&fsm, now, 4500000U, &act), "s1 threshold step");
    check(act.type == SENSOR_ACT_SNIFF_BCN, "s1 starts sniffing at 4.5 V");
    check(act.channel == 0U, "s1 starts on ch 0");
    check(act.rx_window_ms ==
          (uint16_t)(SENSOR_SNIFF_WIN_QUARTER_MS + SENSOR_SNIFF_OVERLAP_MS),
          "s1 uses 265 ms overlapped sniff window");
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_SCAN_BCN,
          "s1 transitions to SCAN_BCN");
}

static void check_segmented_tiling(uint16_t win_ms, uint8_t segs_per_ch)
{
    sensor_fsm_config_t cfg;
    sensor_fsm_t fsm;
    sensor_fsm_action_t act;
    uint32_t t0 = 0xFFFFFF00U;
    uint32_t now = t0;
    uint8_t ch;
    uint8_t seg;

    sensor_fsm_config_init(&cfg, 0x2002U);
    cfg.sniff_window_ms = win_ms;
    check(sensor_fsm_init(&fsm, &cfg, now), "tiling init");

    for (ch = 0U; ch < PROTO_CHANNEL_COUNT; ch++)
    {
        for (seg = 0U; seg < segs_per_ch; seg++)
        {
            uint32_t phase_ms;
            uint32_t expected_next;

            check(sensor_fsm_step(&fsm, now, 4600000U, &act), "tiling step");
            check(act.type == SENSOR_ACT_SNIFF_BCN, "tiling sniff action");
            check(act.channel == ch, "tiling channel index");
            check(act.rx_window_ms ==
                  (uint16_t)(win_ms + SENSOR_SNIFF_OVERLAP_MS),
                  "tiling overlapped window ms");
            check(act.wake_rat_tick == now, "tiling wake_rat_tick");

            phase_ms = (TIME_ELAPSED(now, t0) / SENSOR_RAT_TICKS_PER_MS) %
                       1000U;
            check(phase_ms == (uint32_t)seg * (uint32_t)win_ms,
                  "tiling exact mod-1000 ms phase");

            expected_next = now +
                            ((uint32_t)win_ms * SENSOR_RAT_TICKS_PER_MS) +
                            SENSOR_RECHARGE_SLEEP_TICKS;
            check(fsm.next_wake_tick == expected_next,
                  "tiling 10 s + win_ms pause");
            now = expected_next;
        }
    }

    /* 四信道全扫完且无候选信标时回退至 CHARGE_WAIT。 */
    check(sensor_fsm_step(&fsm, now, 4600000U, &act), "tiling end step");
    check(act.type == SENSOR_ACT_SLEEP, "tiling end sleeps");
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_CHARGE_WAIT,
          "tiling end returns to CHARGE_WAIT");
}

static void test_scenario2a_segmented_sniff_tiling(void)
{
    check_segmented_tiling(SENSOR_SNIFF_WIN_QUARTER_MS, 4U);
    check_segmented_tiling(SENSOR_SNIFF_WIN_HALF_MS, 2U);
}

static void test_scenario2b_multi_relay_select_and_join(void)
{
    sensor_fsm_config_t cfg;
    sensor_fsm_t fsm;
    sensor_fsm_action_t act;
    proto_area_bcn_t bcn;
    proto_join_req_t req;
    proto_join_rsp_t rsp;
    sensor_binding_t binding;
    uint32_t now = 2000000U;
    uint32_t bcn2_sf_start = 0U;
    uint32_t bcn2_sfd = 0U;
    uint32_t elapsed_sf;
    uint32_t cur_sf_start_aligned;
    uint32_t expected_anchor;
    uint32_t expected_wake;
    uint8_t cur_sf_mod;
    uint8_t delta_sf;
    uint8_t step_idx;

    sensor_fsm_config_init(&cfg, 0x3344U);
    check(sensor_fsm_init(&fsm, &cfg, now), "s2b init");

    /* 扫满 4 信道 x 4 段 = 16 段，期间注入 4 个信标候选。 */
    for (step_idx = 0U; step_idx < 16U; step_idx++)
    {
        check(sensor_fsm_step(&fsm, now, 4800000U, &act), "s2b sniff step");
        check(act.type == SENSOR_ACT_SNIFF_BCN, "s2b sniff action");

        if (step_idx == 1U)
        {
            /* (a) 最强 -60 dBm 但 join_permit=false，必须跳过。 */
            (void)memset(&bcn, 0, sizeof(bcn));
            bcn.join_permit = false;
            bcn.area_id = 9U;
            bcn.sf_idx_epoch = 5U;
            bcn.occupied_mask = 0x0001U;
            bcn.free_l2_offset = 1U;
            check(!sensor_fsm_on_bcn_rx(&fsm, &bcn, -60, now + 50000U),
                  "s2b rejects join_permit=false");
        }
        else if (step_idx == 4U)
        {
            /* (b) -62 dBm 但 9 槽位全满 (0x01FF)，必须跳过。 */
            (void)memset(&bcn, 0, sizeof(bcn));
            bcn.join_permit = true;
            bcn.area_id = 8U;
            bcn.sf_idx_epoch = 6U;
            bcn.occupied_mask = PROTO_OCCUPIED_MASK_ALL;
            bcn.free_l2_offset = 2U;
            check(!sensor_fsm_on_bcn_rx(&fsm, &bcn, -62, now + 60000U),
                  "s2b rejects full occupied_mask");
        }
        else if (step_idx == 6U)
        {
            /* (c) 合法但较弱：area_id=1，-78 dBm。 */
            (void)memset(&bcn, 0, sizeof(bcn));
            bcn.join_permit = true;
            bcn.area_id = 1U;
            bcn.sf_idx_epoch = 7U;
            bcn.occupied_mask = 0x0003U;
            bcn.free_l2_offset = 1U;
            check(sensor_fsm_on_bcn_rx(&fsm, &bcn, -78, now + 40000U),
                  "s2b accepts weak valid beacon");
        }
        else if (step_idx == 10U)
        {
            /* (d) 最强合法候选：area_id=2 (ch=2)，-70 dBm。 */
            bcn2_sf_start = now + 100000U;
            bcn2_sfd = bcn2_sf_start + SENSOR_L0_BCN_SFD_OFFSET_TICKS;
            (void)memset(&bcn, 0, sizeof(bcn));
            bcn.join_permit = true;
            bcn.area_id = 2U;
            bcn.sf_idx_epoch = 10U;
            bcn.occupied_mask = 0x000FU;
            bcn.free_l2_offset = 1U;
            check(sensor_fsm_on_bcn_rx(&fsm, &bcn, -70, bcn2_sfd),
                  "s2b accepts strongest valid beacon");
        }

        now = fsm.next_wake_tick;
    }

    /* 扫完后转入 JOINING 并休眠至目标 L2 时刻。 */
    check(sensor_fsm_step(&fsm, now, 4800000U, &act), "s2b post-scan step");
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_JOINING,
          "s2b enters JOINING");
    if (act.type == SENSOR_ACT_SLEEP)
    {
        now = act.wake_rat_tick;
        check(sensor_fsm_step(&fsm, now, 4800000U, &act), "s2b join tx step");
    }

    check(act.type == SENSOR_ACT_TX_JOIN_REQ, "s2b emits TX_JOIN_REQ");
    check(act.channel == 2U, "s2b selects area_id=2 channel 2");
    check(act.rx_window_ms == SENSOR_L2_RX_WINDOW_MS, "s2b rx window 12 ms");
    check(act.tx_len == PROTO_JOIN_REQ_LEN, "s2b tx_len == 5");
    check(proto_decode_join_req(act.tx_buf, act.tx_len, &req),
          "s2b JOIN_REQ decodes cleanly");
    check(!req.is_rejoin, "s2b initial join has is_rejoin=false");
    check(req.target_area_id == 2U, "s2b targets area_id=2");
    check(req.sensor_id == 0x3344U, "s2b carries sensor_id");

    /* 模拟收到 JOIN_RSP：slot_id=4，负相位误差 -800 ticks (-200 us)。 */
    (void)memset(&rsp, 0, sizeof(rsp));
    rsp.accepted = true;
    rsp.area_id = 2U;
    rsp.sensor_id = 0x3344U;
    rsp.slot_id = 4U;
    rsp.sf_nom = proto_local_sf_nom(2U, 4U);
    rsp.local_ch = proto_local_channel(2U);
    rsp.phase_err_ticks = -800;

    check(sensor_fsm_on_join_rsp(&fsm, &rsp, now + 4000U),
          "s2b accepts valid JOIN_RSP");
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_STEADY_L1,
          "s2b transitions to STEADY_L1");
    check(sensor_fsm_get_binding(&fsm, &binding), "s2b binding valid");
    check(binding.area_id == 2U && binding.slot_id == 4U &&
          binding.sf_nom == rsp.sf_nom && binding.local_ch == 2U,
          "s2b binding matches JOIN_RSP");

    elapsed_sf = TIME_ELAPSED(now + 4000U, bcn2_sf_start) /
                 SENSOR_SUPERFRAME_TICKS;
    cur_sf_mod = (uint8_t)((10U + elapsed_sf) % PROTO_SUPERFRAMES_PER_CYCLE);
    delta_sf = (rsp.sf_nom > cur_sf_mod) ?
               (uint8_t)(rsp.sf_nom - cur_sf_mod) :
               (uint8_t)(PROTO_SUPERFRAMES_PER_CYCLE +
                         rsp.sf_nom - cur_sf_mod);
    cur_sf_start_aligned = bcn2_sf_start +
                           (elapsed_sf * SENSOR_SUPERFRAME_TICKS) + 800U;
    expected_anchor = cur_sf_start_aligned +
                      ((uint32_t)delta_sf * SENSOR_SUPERFRAME_TICKS);
    expected_wake = expected_anchor + SENSOR_L1_TX_OFFSET_TICKS;
    check(fsm.nominal_l1_sf_anchor_tick == expected_anchor,
          "s2b anchor aligned with negative phase_err");
    check(fsm.next_wake_tick == expected_wake,
          "s2b next_wake_tick aligned to L1 offset");
    check(!fsm.phase_locked, "s2b join clears phase_locked");
}

static void enter_joining_single_bcn(sensor_fsm_t *fsm,
                                     uint32_t *now_io,
                                     uint16_t area_id)
{
    sensor_fsm_action_t act;
    proto_area_bcn_t bcn;
    uint8_t step_idx;

    for (step_idx = 0U; step_idx < 16U; step_idx++)
    {
        check(sensor_fsm_step(fsm, *now_io, 4700000U, &act), "helper sniff");
        if (step_idx == 0U)
        {
            (void)memset(&bcn, 0, sizeof(bcn));
            bcn.join_permit = true;
            bcn.area_id = area_id;
            bcn.sf_idx_epoch = 0U;
            bcn.occupied_mask = 0x0001U;
            bcn.free_l2_offset = 1U;
            check(sensor_fsm_on_bcn_rx(fsm,
                                       &bcn,
                                       -68,
                                       *now_io + SENSOR_L0_BCN_SFD_OFFSET_TICKS),
                  "helper bcn rx");
        }
        *now_io = fsm->next_wake_tick;
    }

    check(sensor_fsm_step(fsm, *now_io, 4700000U, &act), "helper post-scan");
    check(sensor_fsm_get_state(fsm) == SENSOR_FSM_JOINING, "helper JOINING");
    if (act.type == SENSOR_ACT_SLEEP)
    {
        *now_io = act.wake_rat_tick;
    }
}

static void test_scenario2c_join_reject_and_timeout(void)
{
    sensor_fsm_config_t cfg;
    sensor_fsm_t fsm;
    sensor_fsm_action_t act;
    proto_join_rsp_t rsp;
    uint32_t now = 500000U;
    uint8_t attempt;

    sensor_fsm_config_init(&cfg, 0x5566U);
    check(sensor_fsm_init(&fsm, &cfg, now), "s2c init reject");
    enter_joining_single_bcn(&fsm, &now, 3U);

    check(sensor_fsm_step(&fsm, now, 4700000U, &act), "s2c tx join");
    check(act.type == SENSOR_ACT_TX_JOIN_REQ, "s2c emits join req");

    (void)memset(&rsp, 0, sizeof(rsp));
    rsp.accepted = false;
    rsp.area_id = 3U;
    rsp.sensor_id = 0x5566U;
    check(!sensor_fsm_on_join_rsp(&fsm, &rsp, now + 4000U),
          "s2c rejected JOIN_RSP returns false");
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_CHARGE_WAIT,
          "s2c reject falls back to CHARGE_WAIT");

    /* 3 次入网请求均无响应后自动回退至 CHARGE_WAIT。 */
    now = fsm.next_wake_tick;
    enter_joining_single_bcn(&fsm, &now, 3U);
    for (attempt = 0U; attempt < SENSOR_JOIN_MAX_ATTEMPTS; attempt++)
    {
        check(sensor_fsm_step(&fsm, now, 4700000U, &act), "s2c retry tx");
        check(act.type == SENSOR_ACT_TX_JOIN_REQ, "s2c sends JOIN_REQ");
        now = fsm.next_wake_tick;
    }

    check(sensor_fsm_step(&fsm, now, 4700000U, &act), "s2c max attempt step");
    check(act.type == SENSOR_ACT_SLEEP, "s2c sleeps after 3 failed joins");
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_CHARGE_WAIT,
          "s2c 3x timeout falls back to CHARGE_WAIT");
}

static void restore_helper(sensor_fsm_t *fsm,
                           uint16_t sensor_id,
                           uint16_t area_id,
                           uint8_t slot_id,
                           uint32_t first_wake_tick)
{
    sensor_fsm_config_t cfg;
    sensor_binding_t binding;

    sensor_fsm_config_init(&cfg, sensor_id);
    check(sensor_fsm_init(fsm, &cfg, first_wake_tick), "helper init");

    (void)memset(&binding, 0, sizeof(binding));
    binding.area_id = area_id;
    binding.slot_id = slot_id;
    binding.sf_nom = proto_local_sf_nom(area_id, slot_id);
    binding.local_ch = proto_local_channel(area_id);
    binding.valid = true;

    check(sensor_fsm_restore_binding(fsm, &binding, first_wake_tick),
          "helper restore");
}

static int64_t abs_i64(int64_t v)
{
    return (v < 0) ? -v : v;
}

static void test_scenario3_steady_pi_drift_and_jumps(void)
{
    sensor_fsm_t fsm;
    sensor_fsm_action_t act;
    proto_s_data_t sdata;
    proto_s_ack_t ack;
    uint8_t tx_buf[PROTO_S_DATA_LEN];
    uint32_t sensor_now = 1000000U;
    uint32_t prev_sensor_wake;
    int64_t relay_now = 0;
    int64_t relay_expected = 0;
    int64_t raw_err = 0;
    int64_t drift_per_cycle = 6000;                                            /* +50 ppm over 30 s */
    uint32_t round_idx;
    uint32_t saved_wake;
    uint32_t saved_anchor;
    uint16_t saved_seq;
    int32_t saved_drift;

    restore_helper(&fsm, 0x4101U, 1U, 2U, sensor_now);

    /* 参数校验与无缓存编码防护。 */
    check(!sensor_fsm_set_measurement(NULL, 2500, 5000U),
          "s3 set_measurement rejects NULL");
    check(sensor_fsm_build_s_data(&fsm, tx_buf, PROTO_S_DATA_LEN) == 0U,
          "s3 build_s_data rejects empty cache");
    check(sensor_fsm_build_s_data(NULL, tx_buf, PROTO_S_DATA_LEN) == 0U,
          "s3 build_s_data rejects NULL fsm");
    check(sensor_fsm_build_s_data(&fsm, NULL, PROTO_S_DATA_LEN) == 0U,
          "s3 build_s_data rejects NULL buf");
    check(sensor_fsm_build_s_data(&fsm, tx_buf, PROTO_S_DATA_LEN - 1U) == 0U,
          "s3 build_s_data rejects short buf");
    check(!sensor_fsm_on_s_ack(NULL, &ack, sensor_now),
          "s3 on_s_ack rejects NULL fsm");
    check(!sensor_fsm_on_s_ack(&fsm, NULL, sensor_now),
          "s3 on_s_ack rejects NULL ack");
    sensor_fsm_on_tx_timeout(NULL, sensor_now);

    /* 首轮同步基线，确认不嗅探 L0 并正确编码 S_DATA。 */
    prev_sensor_wake = sensor_now;
    check(sensor_fsm_step(&fsm, sensor_now, 3600000U, &act), "s3 step 0");
    check(act.type == SENSOR_ACT_SAMPLE_AND_TX_DATA, "s3 steady TX action");
    check(act.type != SENSOR_ACT_SNIFF_BCN, "s3 never sniffs L0");
    check(act.need_sample, "s3 L1 requests new sample");
    check(act.channel == proto_local_channel(1U), "s3 uses local_ch");
    check(act.rx_window_ms == SENSOR_L2_RX_WINDOW_MS, "s3 rx window 12 ms");

    check(sensor_fsm_set_measurement(&fsm, 2345, 5120U), "s3 set sample");
    check(sensor_fsm_build_s_data(&fsm, tx_buf, PROTO_S_DATA_LEN) ==
          PROTO_S_DATA_LEN,
          "s3 build_s_data length");
    check(proto_decode_s_data(tx_buf, PROTO_S_DATA_LEN, &sdata),
          "s3 decode S_DATA");
    check(!sdata.is_l2_retry && sdata.slot_id == 2U &&
          sdata.record.temp_centi_c == 2345 &&
          sdata.record.hum_centi_pct == 5120U &&
          sdata.record.seq12 == 0U && sdata.record.age4 == 0U,
          "s3 S_DATA payload matches");

    /* 错槽位号与错 echo_seq_low 的 S_ACK 必须被拒绝且不改状态。 */
    saved_wake = fsm.next_wake_tick;
    saved_anchor = fsm.nominal_l1_sf_anchor_tick;
    saved_seq = fsm.seq12;
    saved_drift = fsm.drift_ticks_per_cycle;

    (void)memset(&ack, 0, sizeof(ack));
    ack.slot_id = 3U;
    ack.echo_seq_low = (uint8_t)(saved_seq & 0xFFU);
    ack.phase_err_ticks = 500;
    check(!sensor_fsm_on_s_ack(&fsm, &ack, sensor_now + 4000U),
          "s3 rejects wrong slot_id");
    check(fsm.next_wake_tick == saved_wake &&
          fsm.nominal_l1_sf_anchor_tick == saved_anchor &&
          fsm.seq12 == saved_seq &&
          fsm.drift_ticks_per_cycle == saved_drift,
          "s3 wrong slot_id leaves state intact");

    ack.slot_id = 2U;
    ack.echo_seq_low = (uint8_t)((saved_seq + 1U) & 0xFFU);
    check(!sensor_fsm_on_s_ack(&fsm, &ack, sensor_now + 4000U),
          "s3 rejects wrong echo_seq_low");
    check(fsm.next_wake_tick == saved_wake &&
          fsm.nominal_l1_sf_anchor_tick == saved_anchor &&
          fsm.seq12 == saved_seq &&
          fsm.drift_ticks_per_cycle == saved_drift,
          "s3 wrong echo_seq_low leaves state intact");

    /* 第 0 轮正常 ACK。 */
    ack.slot_id = 2U;
    ack.echo_seq_low = (uint8_t)(fsm.seq12 & 0xFFU);
    ack.phase_err_ticks = 0;
    check(sensor_fsm_on_s_ack(&fsm, &ack, sensor_now + 4000U),
          "s3 round 0 ACK");

    /* 连续 10 轮 +50 ppm 晶振频偏下闭环收敛。 */
    for (round_idx = 0U; round_idx < 10U; round_idx++)
    {
        uint32_t delta_s;

        sensor_now = fsm.next_wake_tick;
        delta_s = TIME_ELAPSED(sensor_now, prev_sensor_wake);
        prev_sensor_wake = sensor_now;

        relay_now += (int64_t)delta_s + drift_per_cycle;
        relay_expected += (int64_t)SENSOR_CYCLE_TICKS;
        raw_err = relay_now - relay_expected;

        check(sensor_fsm_step(&fsm, sensor_now, 3600000U, &act),
              "s3 drift step");
        check(act.type == SENSOR_ACT_SAMPLE_AND_TX_DATA,
              "s3 drift never sniffs L0");
        ack.echo_seq_low = (uint8_t)(fsm.seq12 & 0xFFU);
        ack.phase_err_ticks = proto_clamp_phase_err_ticks((int32_t)raw_err);
        check(sensor_fsm_on_s_ack(&fsm, &ack, sensor_now + 4000U),
              "s3 drift ACK");
    }
    check(abs_i64(raw_err) <= 1200, "s3 steady 50 ppm converged <= 0.30 ms");

    /* 注入 +10 ms (+40000 ticks) 阶跃跳变，验证 6 轮内收敛。 */
    relay_now += 40000;
    for (round_idx = 0U; round_idx < 6U; round_idx++)
    {
        uint32_t delta_s;
        int16_t clamped_err;

        sensor_now = fsm.next_wake_tick;
        delta_s = TIME_ELAPSED(sensor_now, prev_sensor_wake);
        prev_sensor_wake = sensor_now;

        relay_now += (int64_t)delta_s + drift_per_cycle;
        relay_expected += (int64_t)SENSOR_CYCLE_TICKS;
        raw_err = relay_now - relay_expected;
        clamped_err = proto_clamp_phase_err_ticks((int32_t)raw_err);
        if (round_idx == 0U)
        {
            check(clamped_err == INT16_MAX,
                  "s3 +10 ms jump saturates S_ACK to +32767");
        }

        check(sensor_fsm_step(&fsm, sensor_now, 3600000U, &act),
              "s3 +jump step");
        check(act.type == SENSOR_ACT_SAMPLE_AND_TX_DATA,
              "s3 +jump never sniffs L0");
        ack.echo_seq_low = (uint8_t)(fsm.seq12 & 0xFFU);
        ack.phase_err_ticks = clamped_err;
        check(sensor_fsm_on_s_ack(&fsm, &ack, sensor_now + 4000U),
              "s3 +jump ACK");
    }
    check(abs_i64(raw_err) <= 1200,
          "s3 +10 ms jump converged <= 0.30 ms within 6 rounds");

    /* 注入 -10 ms (-40000 ticks) 阶跃跳变，验证 6 轮内收敛。 */
    relay_now -= 40000;
    for (round_idx = 0U; round_idx < 6U; round_idx++)
    {
        uint32_t delta_s;
        int16_t clamped_err;

        sensor_now = fsm.next_wake_tick;
        delta_s = TIME_ELAPSED(sensor_now, prev_sensor_wake);
        prev_sensor_wake = sensor_now;

        relay_now += (int64_t)delta_s + drift_per_cycle;
        relay_expected += (int64_t)SENSOR_CYCLE_TICKS;
        raw_err = relay_now - relay_expected;
        clamped_err = proto_clamp_phase_err_ticks((int32_t)raw_err);
        if (round_idx == 0U)
        {
            check(clamped_err == INT16_MIN,
                  "s3 -10 ms jump saturates S_ACK to -32768");
        }

        check(sensor_fsm_step(&fsm, sensor_now, 3600000U, &act),
              "s3 -jump step");
        check(act.type == SENSOR_ACT_SAMPLE_AND_TX_DATA,
              "s3 -jump never sniffs L0");
        ack.echo_seq_low = (uint8_t)(fsm.seq12 & 0xFFU);
        ack.phase_err_ticks = clamped_err;
        check(sensor_fsm_on_s_ack(&fsm, &ack, sensor_now + 4000U),
              "s3 -jump ACK");
    }
    check(abs_i64(raw_err) <= 1200,
          "s3 -10 ms jump converged <= 0.30 ms within 6 rounds");

    /* S_ACK 置位 rejoin_req 应清绑定并转入 CHARGE_WAIT。 */
    sensor_now = fsm.next_wake_tick;
    check(sensor_fsm_step(&fsm, sensor_now, 3600000U, &act),
          "s3 rejoin trigger step");
    ack.echo_seq_low = (uint8_t)(fsm.seq12 & 0xFFU);
    ack.rejoin_req = true;
    ack.phase_err_ticks = 0;
    check(sensor_fsm_on_s_ack(&fsm, &ack, sensor_now + 4000U),
          "s3 rejoin ACK accepted");
    check(!fsm.binding.valid, "s3 rejoin clears binding");
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_CHARGE_WAIT,
          "s3 rejoin enters CHARGE_WAIT");
    check(fsm.next_wake_tick ==
          sensor_now + 4000U + SENSOR_RECHARGE_SLEEP_TICKS,
          "s3 rejoin schedules recharge sleep");
}

static void test_scenario4_l2_retry_preserves_seq_and_sample(void)
{
    sensor_fsm_t fsm;
    sensor_fsm_action_t act;
    proto_s_data_t sdata;
    proto_s_ack_t ack;
    uint8_t l1_buf[PROTO_S_DATA_LEN];
    uint32_t l1_wake = 2000000U;
    uint32_t orig_anchor;
    uint32_t l2_1_wake;
    uint32_t l2_2_wake;

    restore_helper(&fsm, 0x4202U, 1U, 2U, l1_wake);
    fsm.seq12 = 10U;
    orig_anchor = fsm.nominal_l1_sf_anchor_tick;

    /* L1 首次发送并缓存负温 -15.25 C。 */
    check(sensor_fsm_step(&fsm, l1_wake, 3500000U, &act), "s4 L1 step");
    check(act.type == SENSOR_ACT_SAMPLE_AND_TX_DATA, "s4 L1 TX action");
    check(act.need_sample, "s4 L1 requests sample");
    check(sensor_fsm_set_measurement(&fsm, -1525, 4560U), "s4 cache sample");
    check(sensor_fsm_build_s_data(&fsm, l1_buf, PROTO_S_DATA_LEN) ==
          PROTO_S_DATA_LEN,
          "s4 build L1 S_DATA");
    check(proto_decode_s_data(l1_buf, PROTO_S_DATA_LEN, &sdata),
          "s4 decode L1 S_DATA");
    check(!sdata.is_l2_retry && sdata.record.seq12 == 10U &&
          sdata.record.temp_centi_c == -1525,
          "s4 L1 frame exact");

    /* L1 超时 -> +1 超帧 L2 重传 #1。 */
    sensor_fsm_on_tx_timeout(&fsm, l1_wake);
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_RETRY_L2,
          "s4 enters RETRY_L2 after L1 timeout");
    check(fsm.l2_retry_attempt == 1U, "s4 l2_retry_attempt == 1");
    l2_1_wake = orig_anchor + SENSOR_SUPERFRAME_TICKS +
                SENSOR_L2_TX_OFFSET_TICKS;
    check(fsm.next_wake_tick == l2_1_wake, "s4 L2 #1 at +1 sf +69 ms");

    check(sensor_fsm_step(&fsm, l2_1_wake, 3500000U, &act), "s4 L2 #1 step");
    check(act.type == SENSOR_ACT_SAMPLE_AND_TX_DATA, "s4 L2 #1 TX action");
    check(!act.need_sample, "s4 L2 #1 must NOT re-sample");
    check(act.tx_len == PROTO_S_DATA_LEN, "s4 L2 #1 auto-built frame");
    check(proto_decode_s_data(act.tx_buf, act.tx_len, &sdata),
          "s4 L2 #1 decode");
    check(sdata.is_l2_retry && sdata.record.seq12 == 10U &&
          sdata.record.temp_centi_c == -1525 &&
          sdata.record.hum_centi_pct == 4560U,
          "s4 L2 #1 preserves seq12 & cached sample");

    /* L2 #1 超时 -> +2 超帧 L2 重传 #2。 */
    sensor_fsm_on_tx_timeout(&fsm, l2_1_wake);
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_RETRY_L2,
          "s4 stays RETRY_L2 after L2 #1 timeout");
    check(fsm.l2_retry_attempt == 2U, "s4 l2_retry_attempt == 2");
    l2_2_wake = orig_anchor + (2U * SENSOR_SUPERFRAME_TICKS) +
                SENSOR_L2_TX_OFFSET_TICKS;
    check(fsm.next_wake_tick == l2_2_wake, "s4 L2 #2 at +2 sf +69 ms");

    check(sensor_fsm_step(&fsm, l2_2_wake, 3500000U, &act), "s4 L2 #2 step");
    check(act.type == SENSOR_ACT_SAMPLE_AND_TX_DATA, "s4 L2 #2 TX action");
    check(!act.need_sample, "s4 L2 #2 must NOT re-sample");
    check(act.tx_len == PROTO_S_DATA_LEN, "s4 L2 #2 auto-built frame");
    check(proto_decode_s_data(act.tx_buf, act.tx_len, &sdata),
          "s4 L2 #2 decode");
    check(sdata.is_l2_retry && sdata.record.seq12 == 10U &&
          sdata.record.temp_centi_c == -1525 &&
          sdata.record.hum_centi_pct == 4560U,
          "s4 L2 #2 preserves seq12 & cached sample");

    /* L2 #2 收到 S_ACK：下轮 L1 须精确对齐原 SF_nom + 30.00 s。 */
    (void)memset(&ack, 0, sizeof(ack));
    ack.slot_id = 2U;
    ack.echo_seq_low = 10U;
    ack.phase_err_ticks = 0;
    check(sensor_fsm_on_s_ack(&fsm, &ack, l2_2_wake + 4000U),
          "s4 L2 #2 ACK accepted");
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_STEADY_L1,
          "s4 returns to STEADY_L1");
    check(fsm.next_wake_tick ==
          orig_anchor + SENSOR_CYCLE_TICKS + SENSOR_L1_TX_OFFSET_TICKS,
          "s4 next L1 not shifted by +2 s");
    check(fsm.seq12 == 11U, "s4 seq12 incremented by 1");
    check(fsm.missed_rounds == 0U && fsm.l2_retry_attempt == 0U &&
          !fsm.has_cached_sample,
          "s4 counters and cache cleared");
}

static void test_scenario5_three_missed_rounds_reacquire(void)
{
    sensor_fsm_t fsm;
    sensor_fsm_action_t act;
    proto_s_data_t sdata;
    uint32_t now = 3000000U;
    uint8_t round_idx;
    uint16_t start_seq = 50U;

    restore_helper(&fsm, 0x4303U, 2U, 3U, now);
    fsm.seq12 = start_seq;

    for (round_idx = 0U; round_idx < SENSOR_MAX_MISSED_ROUNDS; round_idx++)
    {
        uint32_t round_anchor = fsm.nominal_l1_sf_anchor_tick;
        uint16_t expected_seq = (uint16_t)(start_seq + round_idx);

        check(sensor_fsm_step(&fsm, now, 3500000U, &act), "s5 L1 step");
        check(act.need_sample, "s5 L1 needs sample");
        check(sensor_fsm_set_measurement(&fsm, 2600, 4000U),
              "s5 set measurement");
        sensor_fsm_on_tx_timeout(&fsm, now);

        now = fsm.next_wake_tick;
        check(sensor_fsm_step(&fsm, now, 3500000U, &act), "s5 L2 #1 step");
        check(!act.need_sample, "s5 L2 #1 reuses sample");
        check(proto_decode_s_data(act.tx_buf, act.tx_len, &sdata),
              "s5 L2 #1 decode");
        check(sdata.is_l2_retry && sdata.record.seq12 == expected_seq,
              "s5 L2 #1 keeps seq12");
        sensor_fsm_on_tx_timeout(&fsm, now);

        now = fsm.next_wake_tick;
        check(sensor_fsm_step(&fsm, now, 3500000U, &act), "s5 L2 #2 step");
        check(!act.need_sample, "s5 L2 #2 reuses sample");
        check(proto_decode_s_data(act.tx_buf, act.tx_len, &sdata),
              "s5 L2 #2 decode");
        check(sdata.is_l2_retry && sdata.record.seq12 == expected_seq,
              "s5 L2 #2 keeps seq12");
        sensor_fsm_on_tx_timeout(&fsm, now);

        check(fsm.missed_rounds == (uint8_t)(round_idx + 1U),
              "s5 missed_rounds increments per round");
        check(fsm.seq12 == (uint16_t)(expected_seq + 1U),
              "s5 seq12 increments once per round");

        if (round_idx < (SENSOR_MAX_MISSED_ROUNDS - 1U))
        {
            check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_STEADY_L1,
                  "s5 stays STEADY_L1 before 3rd miss");
            check(fsm.binding.valid, "s5 keeps binding before 3rd miss");
            check(fsm.next_wake_tick ==
                  round_anchor + SENSOR_CYCLE_TICKS + SENSOR_L1_TX_OFFSET_TICKS,
                  "s5 advances to next cycle L1");
            now = fsm.next_wake_tick;
        }
        else
        {
            check(!fsm.binding.valid, "s5 drops binding on 3rd miss");
            check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_CHARGE_WAIT,
                  "s5 transitions to CHARGE_WAIT on 3rd miss");
            check(fsm.next_wake_tick == now, "s5 immediate re-acquire wake");
        }
    }

    /* 供电 >= 4.5 V 时应自动转入 SCAN_BCN 发起重入网。 */
    check(sensor_fsm_step(&fsm, now, 4500000U, &act), "s5 re-acquire step");
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_SCAN_BCN,
          "s5 enters SCAN_BCN");
    check(act.type == SENSOR_ACT_SNIFF_BCN, "s5 emits SNIFF_BCN");
}

static void test_scenario6_wrap_seq12_and_brownout(void)
{
    sensor_fsm_t fsm;
    sensor_fsm_action_t act;
    proto_s_ack_t ack;
    uint32_t now = 0xFC000000U;
    uint32_t prev_wake;
    bool wrapped_rat = false;
    bool saw_4095 = false;
    bool saw_0_after_4095 = false;
    uint32_t cycle;

    restore_helper(&fsm, 0x4404U, 3U, 5U, now);
    fsm.seq12 = PROTO_SEQ12_MAX - 5U;

    /* 稳态欠压（< 3.2 V）跳过本轮发送但保留绑定与 30 s 节拍。 */
    prev_wake = now;
    check(sensor_fsm_step(&fsm, now, SENSOR_STEADY_MIN_UV - 1U, &act),
          "s6 brown-out step");
    check(act.type == SENSOR_ACT_SLEEP, "s6 brown-out skips TX");
    check(fsm.binding.valid, "s6 brown-out keeps binding");
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_STEADY_L1,
          "s6 brown-out stays STEADY_L1");
    check(TIME_ELAPSED(act.wake_rat_tick, prev_wake) == SENSOR_CYCLE_TICKS,
          "s6 brown-out preserves exact 30 s cadence");
    now = act.wake_rat_tick;

    /* 跨 0xFFFFFFFF -> 0x00000000 连续运行 40 个 30 s 周期。 */
    (void)memset(&ack, 0, sizeof(ack));
    ack.slot_id = 5U;
    ack.phase_err_ticks = 0;

    for (cycle = 0U; cycle < 40U; cycle++)
    {
        uint16_t cur_seq = fsm.seq12;

        prev_wake = now;
        check(sensor_fsm_step(&fsm, now, SENSOR_STEADY_MIN_UV, &act),
              "s6 wrap step");
        check(act.type == SENSOR_ACT_SAMPLE_AND_TX_DATA, "s6 wrap TX");
        check(act.wake_rat_tick == now, "s6 wrap wake matches");

        if (cur_seq == PROTO_SEQ12_MAX)
        {
            saw_4095 = true;
        }
        else if (saw_4095 && (cur_seq == 0U))
        {
            saw_0_after_4095 = true;
        }

        ack.echo_seq_low = (uint8_t)(cur_seq & 0xFFU);
        check(sensor_fsm_on_s_ack(&fsm, &ack, now + 4000U), "s6 wrap ACK");

        now = fsm.next_wake_tick;
        check(TIME_ELAPSED(now, prev_wake) == SENSOR_CYCLE_TICKS,
              "s6 exact 30 s wake alignment across wrap");
        if (now < prev_wake)
        {
            wrapped_rat = true;
        }
    }

    check(wrapped_rat, "s6 crossed 32-bit RAT 0xFFFFFFFF -> 0");
    check(saw_4095 && saw_0_after_4095, "s6 seq12 wrapped 4095 -> 0");
}

static void test_regression_rejoin_flag(void)
{
    sensor_fsm_config_t cfg;
    sensor_fsm_t fsm;
    sensor_fsm_action_t act;
    proto_join_req_t req;
    proto_join_rsp_t rsp;
    proto_s_ack_t ack;
    uint32_t now = 100000U;
    uint8_t round_idx;

    sensor_fsm_config_init(&cfg, 0x6001U);
    check(sensor_fsm_init(&fsm, &cfg, now), "reg rejoin init");

    /* 首次冷启动入网：JOIN_REQ.is_rejoin 必须为 false。 */
    enter_joining_single_bcn(&fsm, &now, 1U);
    check(sensor_fsm_step(&fsm, now, 4700000U, &act), "reg rejoin cold tx");
    check(act.type == SENSOR_ACT_TX_JOIN_REQ, "reg rejoin cold action");
    check(proto_decode_join_req(act.tx_buf, act.tx_len, &req),
          "reg rejoin cold decode");
    check(!req.is_rejoin, "reg rejoin cold has is_rejoin=false");

    (void)memset(&rsp, 0, sizeof(rsp));
    rsp.accepted = true;
    rsp.area_id = 1U;
    rsp.sensor_id = 0x6001U;
    rsp.slot_id = 2U;
    rsp.sf_nom = proto_local_sf_nom(1U, 2U);
    rsp.local_ch = proto_local_channel(1U);
    rsp.phase_err_ticks = 0;
    check(sensor_fsm_on_join_rsp(&fsm, &rsp, now + 4000U),
          "reg rejoin cold accepted");
    check(!fsm.rejoin_pending, "reg rejoin cleared after cold accept");

    /* 收到 S_ACK(rejoin_req=true) 后重入网：is_rejoin 必须为 true。 */
    now = fsm.next_wake_tick;
    check(sensor_fsm_step(&fsm, now, 3600000U, &act), "reg rejoin l1 step");
    (void)memset(&ack, 0, sizeof(ack));
    ack.slot_id = 2U;
    ack.echo_seq_low = (uint8_t)(fsm.seq12 & 0xFFU);
    ack.rejoin_req = true;
    check(sensor_fsm_on_s_ack(&fsm, &ack, now + 4000U),
          "reg rejoin s_ack accepted");
    check(fsm.rejoin_pending, "reg rejoin pending after rejoin_req");
    check(!fsm.best_bcn.valid, "reg rejoin clears best_bcn");

    now = fsm.next_wake_tick;
    enter_joining_single_bcn(&fsm, &now, 1U);
    check(sensor_fsm_step(&fsm, now, 4700000U, &act), "reg rejoin req tx");
    check(act.type == SENSOR_ACT_TX_JOIN_REQ, "reg rejoin req action");
    check(proto_decode_join_req(act.tx_buf, act.tx_len, &req),
          "reg rejoin req decode");
    check(req.is_rejoin, "reg rejoin after rejoin_req has is_rejoin=true");

    check(sensor_fsm_on_join_rsp(&fsm, &rsp, now + 4000U),
          "reg rejoin accepted");
    check(!fsm.rejoin_pending, "reg rejoin cleared after accept");

    /* 连续 3 轮失联后重入网：is_rejoin 必须为 true。 */
    now = fsm.next_wake_tick;
    for (round_idx = 0U; round_idx < SENSOR_MAX_MISSED_ROUNDS; round_idx++)
    {
        check(sensor_fsm_step(&fsm, now, 3600000U, &act), "reg miss l1");
        sensor_fsm_on_tx_timeout(&fsm, now);
        now = fsm.next_wake_tick;
        check(sensor_fsm_step(&fsm, now, 3600000U, &act), "reg miss l2 #1");
        sensor_fsm_on_tx_timeout(&fsm, now);
        now = fsm.next_wake_tick;
        check(sensor_fsm_step(&fsm, now, 3600000U, &act), "reg miss l2 #2");
        sensor_fsm_on_tx_timeout(&fsm, now);
        now = fsm.next_wake_tick;
    }
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_CHARGE_WAIT,
          "reg miss enters CHARGE_WAIT");
    check(fsm.rejoin_pending, "reg miss sets rejoin_pending");

    enter_joining_single_bcn(&fsm, &now, 1U);
    check(sensor_fsm_step(&fsm, now, 4700000U, &act), "reg miss rejoin tx");
    check(proto_decode_join_req(act.tx_buf, act.tx_len, &req),
          "reg miss rejoin decode");
    check(req.is_rejoin, "reg rejoin after 3 misses has is_rejoin=true");
}

static void test_regression_weak_teg_stale_beacon(void)
{
    sensor_fsm_config_t cfg;
    sensor_fsm_t fsm;
    sensor_fsm_action_t act;
    proto_area_bcn_t bcn;
    proto_join_rsp_t rsp;
    uint32_t t0 = 1000000U;
    uint32_t now = t0;
    uint32_t bcn_sf_start = 0U;
    uint32_t bcn_sfd = 0U;
    uint32_t dither_sleep = SENSOR_RECHARGE_SLEEP_TICKS +
                            (125U * SENSOR_RAT_TICKS_PER_MS);
    uint8_t seg;
    uint8_t wait_idx;

    /* 复现弱取能 614 s 扫描（> 536.87 s 半量程）：必须丢弃过期信标。 */
    sensor_fsm_config_init(&cfg, 0x6002U);
    check(sensor_fsm_init(&fsm, &cfg, now), "reg stale init");

    (void)memset(&bcn, 0, sizeof(bcn));
    bcn.join_permit = true;
    bcn.area_id = 2U;
    bcn.sf_idx_epoch = 4U;
    bcn.occupied_mask = 0x0001U;
    bcn.free_l2_offset = 1U;

    for (seg = 0U; seg < 16U; seg++)
    {
        if (seg > 0U)
        {
            for (wait_idx = 0U; wait_idx < 3U; wait_idx++)
            {
                check(sensor_fsm_step(&fsm, now, 4400000U, &act),
                      "reg stale low-V wait");
                check(act.type == SENSOR_ACT_SLEEP,
                      "reg stale sleeps while charging");
                now = act.wake_rat_tick;
            }
        }

        check(sensor_fsm_step(&fsm, now, 4600000U, &act), "reg stale sniff");
        check(act.type == SENSOR_ACT_SNIFF_BCN, "reg stale sniff action");
        if (seg == 0U)
        {
            bcn_sfd = now + SENSOR_L0_BCN_SFD_OFFSET_TICKS;
            check(sensor_fsm_on_bcn_rx(&fsm, &bcn, -65, bcn_sfd),
                  "reg stale captures bcn at seg 0");
        }
        now = fsm.next_wake_tick;
    }

    check(TIME_ELAPSED(now, t0) == (614U * 1000U * SENSOR_RAT_TICKS_PER_MS),
          "reg stale scan elapsed exact 614 s");
    check(sensor_fsm_step(&fsm, now, 4600000U, &act), "reg stale post-scan");
    check(act.type == SENSOR_ACT_SLEEP, "reg stale sleeps instead of W_pipe");
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_CHARGE_WAIT,
          "reg stale returns to CHARGE_WAIT");
    check(!fsm.best_bcn.valid, "reg stale clears expired beacon");
    check(TIME_ELAPSED(act.wake_rat_tick, now) == dither_sleep,
          "reg stale short 10.125 s sleep (never 460 s)");

    /* 验证亚毫秒多次调用不丢失信标年龄余数，且新鲜信标精确对齐 +69 ms。 */
    now = act.wake_rat_tick;
    for (seg = 0U; seg < 16U; seg++)
    {
        check(sensor_fsm_step(&fsm, now, 4600000U, &act), "reg fresh sniff");
        if (seg == 15U)
        {
            bcn_sf_start = now + 50000U;
            bcn_sfd = bcn_sf_start + SENSOR_L0_BCN_SFD_OFFSET_TICKS;
            check(sensor_fsm_on_bcn_rx(&fsm, &bcn, -66, bcn_sfd),
                  "reg fresh captures bcn at seg 15");
            check(sensor_fsm_step(&fsm, bcn_sfd + 2000U, 4600000U, &act),
                  "reg fresh sub-ms tick 1");
            check(fsm.best_bcn_age_ms == 0U, "reg fresh 0.5 ms stays 0");
            check(sensor_fsm_step(&fsm, bcn_sfd + 4000U, 4600000U, &act),
                  "reg fresh sub-ms tick 2");
            check(fsm.best_bcn_age_ms == 1U,
                  "reg fresh 0.5+0.5 ms preserves remainder");
        }
        now = fsm.next_wake_tick;
    }

    check(sensor_fsm_step(&fsm, now, 4600000U, &act), "reg fresh post-scan");
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_JOINING,
          "reg fresh enters JOINING");
    check((TIME_ELAPSED(act.wake_rat_tick, bcn_sf_start) %
           SENSOR_SUPERFRAME_TICKS) == SENSOR_L2_TX_OFFSET_TICKS,
          "reg fresh joins at exact +69.00 ms L2 phase");

    /* JOINING 等充电期间信标过期必须退回 CHARGE_WAIT 而非盲发。 */
    now = act.wake_rat_tick;
    for (wait_idx = 0U; wait_idx < 16U; wait_idx++)
    {
        check(sensor_fsm_step(&fsm, now, 4400000U, &act),
              "reg joining low-V wait");
        now = act.wake_rat_tick;
    }
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_JOINING,
          "reg joining still active before 180 s");
    check(sensor_fsm_step(&fsm, now, 4400000U, &act),
          "reg joining wait past 180 s");
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_JOINING,
          "reg joining waits one last step near 180 s");
    now = act.wake_rat_tick;
    check(sensor_fsm_step(&fsm, now, 4600000U, &act),
          "reg joining stale guard");
    check(act.type == SENSOR_ACT_SLEEP, "reg joining stale blocks TX");
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_CHARGE_WAIT,
          "reg joining stale returns to CHARGE_WAIT");
    check(TIME_ELAPSED(act.wake_rat_tick, now) == dither_sleep,
          "reg joining stale uses 10.125 s dither sleep");

    /* on_join_rsp 接收时刻若信标已过期同样必须拒绝并退回 CHARGE_WAIT。 */
    now = act.wake_rat_tick;
    enter_joining_single_bcn(&fsm, &now, 2U);
    (void)memset(&rsp, 0, sizeof(rsp));
    rsp.accepted = true;
    rsp.area_id = 2U;
    rsp.sensor_id = 0x6002U;
    rsp.slot_id = 1U;
    rsp.sf_nom = proto_local_sf_nom(2U, 1U);
    rsp.local_ch = proto_local_channel(2U);
    fsm.best_bcn_age_ms = SENSOR_BCN_MAX_AGE_MS;
    check(!sensor_fsm_on_join_rsp(&fsm, &rsp, fsm.best_bcn_last_tick + 8000U),
          "reg on_join_rsp rejects stale beacon");
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_CHARGE_WAIT,
          "reg on_join_rsp stale returns to CHARGE_WAIT");
    check(!fsm.best_bcn.valid, "reg on_join_rsp stale clears best_bcn");
}

static void test_regression_retry_l2_brownout_seq12(void)
{
    sensor_fsm_t fsm;
    sensor_fsm_action_t act;
    proto_s_data_t sdata;
    uint8_t buf[PROTO_S_DATA_LEN];
    uint32_t now = 2000000U;

    restore_helper(&fsm, 0x6003U, 1U, 2U, now);
    fsm.seq12 = 42U;

    /* Round 1: L1 发送 seq12=42, temp=2500，随后 ACK 超时进入 RETRY_L2。 */
    check(sensor_fsm_step(&fsm, now, 3500000U, &act), "reg bo l1 step");
    check(sensor_fsm_set_measurement(&fsm, 2500, 5000U), "reg bo l1 sample");
    check(sensor_fsm_build_s_data(&fsm, buf, PROTO_S_DATA_LEN) ==
          PROTO_S_DATA_LEN,
          "reg bo l1 build");
    check(proto_decode_s_data(buf, PROTO_S_DATA_LEN, &sdata),
          "reg bo l1 decode");
    check(sdata.record.seq12 == 42U && sdata.record.temp_centi_c == 2500,
          "reg bo l1 frame exact");
    sensor_fsm_on_tx_timeout(&fsm, now);
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_RETRY_L2,
          "reg bo enters RETRY_L2");

    /* L2 唤醒遭遇 3.1 V 欠压跳过：必须递增 seq12 防止下轮重号。 */
    now = fsm.next_wake_tick;
    check(sensor_fsm_step(&fsm, now, 3100000U, &act), "reg bo l2 brownout");
    check(act.type == SENSOR_ACT_SLEEP, "reg bo skips TX at 3.1 V");
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_STEADY_L1,
          "reg bo returns to STEADY_L1");
    check(!fsm.has_cached_sample, "reg bo clears cached sample");
    check(fsm.seq12 == 43U, "reg bo increments seq12 to 43");

    /* Round 2: 新采样 temp=3500 必须携带 seq12=43。 */
    now = act.wake_rat_tick;
    check(sensor_fsm_step(&fsm, now, 3500000U, &act), "reg bo round2 step");
    check(act.need_sample, "reg bo round2 requests new sample");
    check(sensor_fsm_set_measurement(&fsm, 3500, 5100U),
          "reg bo round2 sample");
    check(sensor_fsm_build_s_data(&fsm, buf, PROTO_S_DATA_LEN) ==
          PROTO_S_DATA_LEN,
          "reg bo round2 build");
    check(proto_decode_s_data(buf, PROTO_S_DATA_LEN, &sdata),
          "reg bo round2 decode");
    check(sdata.record.seq12 == 43U && sdata.record.temp_centi_c == 3500,
          "reg bo round2 carries seq12=43 and temp=3500");
}

static void check_empty_scan_dither(uint16_t win_ms,
                                    uint8_t segs_per_ch,
                                    uint32_t expected_dither_ms)
{
    sensor_fsm_config_t cfg;
    sensor_fsm_t fsm;
    sensor_fsm_action_t act;
    uint32_t t0 = 4000000U;
    uint32_t now = t0;
    uint32_t total_segs = (uint32_t)PROTO_CHANNEL_COUNT * (uint32_t)segs_per_ch;
    uint32_t seg;
    uint32_t phase_ms;

    sensor_fsm_config_init(&cfg, 0x6004U);
    cfg.sniff_window_ms = win_ms;
    check(sensor_fsm_init(&fsm, &cfg, now), "reg dither init");

    for (seg = 0U; seg < total_segs; seg++)
    {
        check(sensor_fsm_step(&fsm, now, 4700000U, &act), "reg dither sniff");
        check(act.type == SENSOR_ACT_SNIFF_BCN, "reg dither sniff action");
        now = fsm.next_wake_tick;
    }

    check(sensor_fsm_step(&fsm, now, 4700000U, &act), "reg dither fallback");
    check(act.type == SENSOR_ACT_SLEEP, "reg dither fallback sleeps");
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_CHARGE_WAIT,
          "reg dither fallback enters CHARGE_WAIT");

    now = act.wake_rat_tick;
    check(sensor_fsm_step(&fsm, now, 4700000U, &act), "reg dither round2");
    check(act.type == SENSOR_ACT_SNIFF_BCN, "reg dither round2 sniffs");
    phase_ms = (TIME_ELAPSED(act.wake_rat_tick, t0) /
                SENSOR_RAT_TICKS_PER_MS) % 1000U;
    check(phase_ms == expected_dither_ms, "reg dither shifts round2 phase");
}

static void test_regression_boundary_straddling_beacon(void)
{
    sensor_fsm_config_t cfg;
    sensor_fsm_t fsm;
    sensor_fsm_action_t act;
    proto_area_bcn_t bcn;
    uint32_t t0 = 3000000U;
    uint32_t now = t0;
    uint32_t bcn_start = t0 + (242U * SENSOR_RAT_TICKS_PER_MS);
    uint32_t bcn_sfd = bcn_start + SENSOR_L0_BCN_SFD_OFFSET_TICKS;
    uint32_t bcn_end = bcn_start + (10880U * 4U);
    uint8_t seg;

    /* 10.88 ms 信标占 [242.00..252.88] ms，必须被第 0 段 [0..265] ms 完整捕获。 */
    sensor_fsm_config_init(&cfg, 0x6004U);
    check(sensor_fsm_init(&fsm, &cfg, now), "reg straddle init");
    check(sensor_fsm_step(&fsm, now, 4700000U, &act), "reg straddle seg0");
    check(act.type == SENSOR_ACT_SNIFF_BCN, "reg straddle seg0 sniff");
    check(act.rx_window_ms == 265U, "reg straddle window 265 ms");
    check(TIME_AFTER_EQ(bcn_start, act.wake_rat_tick),
          "reg straddle bcn starts inside seg0");
    check(TIME_AFTER_EQ(act.wake_rat_tick +
                        ((uint32_t)act.rx_window_ms * SENSOR_RAT_TICKS_PER_MS),
                        bcn_end),
          "reg straddle bcn ends inside seg0");

    (void)memset(&bcn, 0, sizeof(bcn));
    bcn.join_permit = true;
    bcn.area_id = 0U;
    bcn.sf_idx_epoch = 3U;
    bcn.occupied_mask = 0x0001U;
    bcn.free_l2_offset = 1U;
    check(sensor_fsm_on_bcn_rx(&fsm, &bcn, -64, bcn_sfd),
          "reg straddle captured intact on round 1");

    now = fsm.next_wake_tick;
    for (seg = 1U; seg < 16U; seg++)
    {
        check(sensor_fsm_step(&fsm, now, 4700000U, &act),
              "reg straddle rest seg");
        now = fsm.next_wake_tick;
    }
    check(sensor_fsm_step(&fsm, now, 4700000U, &act), "reg straddle finish");
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_JOINING,
          "reg straddle enters JOINING on round 1");

    /* 空扫回退时第 2 轮起点相位必须抖动 +125 ms / +250 ms（mod 1000 ms）。 */
    check_empty_scan_dither(SENSOR_SNIFF_WIN_QUARTER_MS, 4U, 125U);
    check_empty_scan_dither(SENSOR_SNIFF_WIN_HALF_MS, 2U, 250U);
}

static void test_regression_restore_and_missing_sample(void)
{
    sensor_fsm_config_t cfg;
    sensor_fsm_t fsm;
    sensor_binding_t binding;
    sensor_fsm_action_t act;
    uint32_t now = 5000000U;

    sensor_fsm_config_init(&cfg, 0x6005U);
    check(sensor_fsm_init(&fsm, &cfg, now), "reg restore init");

    /* 人为注入脏状态，验证 restore_binding 彻底清理残留缓存与标志。 */
    fsm.has_cached_sample = true;
    fsm.cached_temp_centi_c = 1234;
    fsm.best_bcn.valid = true;
    fsm.best_bcn_age_ms = 9000U;
    fsm.best_bcn_last_tick = 1111U;
    fsm.rejoin_pending = true;
    fsm.phase_locked = true;

    (void)memset(&binding, 0, sizeof(binding));
    binding.area_id = 1U;
    binding.slot_id = 3U;
    binding.sf_nom = proto_local_sf_nom(1U, 3U);
    binding.local_ch = proto_local_channel(1U);
    binding.valid = true;

    check(sensor_fsm_restore_binding(&fsm, &binding, now),
          "reg restore succeeds");
    check(!fsm.has_cached_sample, "reg restore clears has_cached_sample");
    check(!fsm.best_bcn.valid, "reg restore clears best_bcn.valid");
    check(fsm.best_bcn_age_ms == 0U && fsm.best_bcn_last_tick == 0U,
          "reg restore clears best_bcn age state");
    check(!fsm.rejoin_pending, "reg restore clears rejoin_pending");
    check(!fsm.phase_locked, "reg restore clears phase_locked");

    /* L1 未写入采样即超时进入 RETRY_L2 时，need_sample 必须为 true。 */
    check(sensor_fsm_step(&fsm, now, 3500000U, &act), "reg miss_s l1 step");
    check(act.need_sample && (act.tx_len == 0U),
          "reg miss_s l1 requests sample without stale frame");
    sensor_fsm_on_tx_timeout(&fsm, now);
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_RETRY_L2,
          "reg miss_s enters RETRY_L2");

    now = fsm.next_wake_tick;
    check(sensor_fsm_step(&fsm, now, 3500000U, &act), "reg miss_s l2 step");
    check(act.type == SENSOR_ACT_SAMPLE_AND_TX_DATA, "reg miss_s l2 action");
    check(act.need_sample, "reg miss_s l2 sets need_sample=true");
    check(act.tx_len == 0U, "reg miss_s l2 emits no empty frame");
}

static void test_regression_option_a_vdds_thresholds(void)
{
    sensor_fsm_config_t cfg;
    sensor_fsm_t fsm;
    sensor_fsm_action_t act;
    sensor_binding_t binding;
    proto_s_ack_t ack;
    uint32_t now = 1000000U;
    uint32_t prev_wake;

    sensor_fsm_config_init(&cfg, 0x7001U);
    cfg.vin_min_uv = 3000000U;
    cfg.steady_min_uv = 2850000U;
    check(sensor_fsm_init(&fsm, &cfg, now), "optA init");

    /* 2.999999 V 必须停留在 CHARGE_WAIT 休眠等待。 */
    check(sensor_fsm_step(&fsm, now, 2999999U, &act), "optA 2.999999 V step");
    check(act.type == SENSOR_ACT_SLEEP, "optA 2.999999 V sleeps");
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_CHARGE_WAIT,
          "optA 2.999999 V stays in CHARGE_WAIT");

    /* 到达 3.000000 V 准入门限后进入 SCAN_BCN。 */
    now = act.wake_rat_tick;
    check(sensor_fsm_step(&fsm, now, 3000000U, &act), "optA 3.000000 V step");
    check(act.type == SENSOR_ACT_SNIFF_BCN, "optA 3.000000 V sniffs");
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_SCAN_BCN,
          "optA 3.000000 V enters SCAN_BCN");

    /* 稳态 2.850000 V 允许继续 L1 采样发送。 */
    (void)memset(&binding, 0, sizeof(binding));
    binding.area_id = 1U;
    binding.slot_id = 2U;
    binding.sf_nom = proto_local_sf_nom(1U, 2U);
    binding.local_ch = proto_local_channel(1U);
    binding.valid = true;
    check(sensor_fsm_restore_binding(&fsm, &binding, now), "optA restore");

    check(sensor_fsm_step(&fsm, now, 2850000U, &act), "optA 2.850000 V step");
    check(act.type == SENSOR_ACT_SAMPLE_AND_TX_DATA,
          "optA 2.850000 V sustains STEADY_L1 TX");
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_STEADY_L1,
          "optA stays STEADY_L1 at 2.850000 V");

    (void)memset(&ack, 0, sizeof(ack));
    ack.slot_id = 2U;
    ack.echo_seq_low = (uint8_t)(fsm.seq12 & 0xFFU);
    ack.phase_err_ticks = 0;
    check(sensor_fsm_on_s_ack(&fsm, &ack, now + 4000U), "optA ack");

    /* 2.849999 V 触发稳态欠压保护：跳过发送但保留绑定与 30 s 节拍。 */
    prev_wake = fsm.next_wake_tick;
    now = prev_wake;
    check(sensor_fsm_step(&fsm, now, 2849999U, &act), "optA 2.849999 V step");
    check(act.type == SENSOR_ACT_SLEEP, "optA 2.849999 V skips TX");
    check(fsm.binding.valid, "optA 2.849999 V preserves binding");
    check(sensor_fsm_get_state(&fsm) == SENSOR_FSM_STEADY_L1,
          "optA 2.849999 V stays STEADY_L1");
    check(TIME_ELAPSED(act.wake_rat_tick, prev_wake) == SENSOR_CYCLE_TICKS,
          "optA 2.849999 V preserves 30 s cadence");
}

static void test_regression_pi_warmstart_and_high_drift(void)
{
    sensor_fsm_t fsm;
    sensor_fsm_action_t act;
    proto_s_ack_t ack;
    uint32_t sensor_now;
    uint32_t prev_sensor_wake;
    int64_t relay_now;
    int64_t relay_expected;
    int64_t raw_err;
    int64_t drift_per_cycle;
    uint32_t round_idx;

    /* 子项 A：复现第 3 轮实板 -105 ppm、初偏 +13669 且每 3 轮走 L2 #1。 */
    sensor_now = 1000000U;
    drift_per_cycle = -12600;
    restore_helper(&fsm, 0x7101U, 1U, 2U, sensor_now);
    prev_sensor_wake = sensor_now;
    relay_now = 13669;
    relay_expected = 0;

    check(sensor_fsm_step(&fsm, sensor_now, 3600000U, &act), "piA r0 step");
    check(sensor_fsm_set_measurement(&fsm, 2500, 5000U), "piA r0 sample");
    (void)memset(&ack, 0, sizeof(ack));
    ack.slot_id = 2U;
    ack.echo_seq_low = (uint8_t)(fsm.seq12 & 0xFFU);
    ack.phase_err_ticks = proto_clamp_phase_err_ticks((int32_t)relay_now);
    check(sensor_fsm_on_s_ack(&fsm, &ack, sensor_now + 4000U), "piA r0 ACK");
    check(fsm.drift_ticks_per_cycle == 0, "piA r0 keeps drift at 0");
    check(fsm.phase_locked, "piA r0 sets phase_locked");

    for (round_idx = 1U; round_idx <= 12U; round_idx++)
    {
        uint32_t delta_s;

        sensor_now = fsm.next_wake_tick;
        delta_s = TIME_ELAPSED(sensor_now, prev_sensor_wake);
        prev_sensor_wake = sensor_now;
        relay_now += (int64_t)delta_s +
                     (((int64_t)delta_s * drift_per_cycle) /
                      (int64_t)SENSOR_CYCLE_TICKS);
        relay_expected += (int64_t)SENSOR_CYCLE_TICKS;

        check(sensor_fsm_step(&fsm, sensor_now, 3600000U, &act),
              "piA L1 step");
        check(sensor_fsm_set_measurement(&fsm, 2500, 5000U),
              "piA L1 sample");

        if ((round_idx % 3U) == 0U)
        {
            sensor_fsm_on_tx_timeout(&fsm, sensor_now);
            sensor_now = fsm.next_wake_tick;
            delta_s = TIME_ELAPSED(sensor_now, prev_sensor_wake);
            prev_sensor_wake = sensor_now;
            relay_now += (int64_t)delta_s +
                         (((int64_t)delta_s * drift_per_cycle) /
                          (int64_t)SENSOR_CYCLE_TICKS);
            raw_err = relay_now -
                      (relay_expected + (int64_t)SENSOR_SUPERFRAME_TICKS +
                       ((int64_t)SENSOR_L2_TX_OFFSET_TICKS -
                        (int64_t)SENSOR_L1_TX_OFFSET_TICKS));

            check(sensor_fsm_step(&fsm, sensor_now, 3600000U, &act),
                  "piA L2 #1 step");
            check(!act.need_sample, "piA L2 #1 reuses cached sample");
        }
        else
        {
            raw_err = relay_now - relay_expected;
        }

        if (round_idx >= 5U)
        {
            check(abs_i64(raw_err) <= 2000, "piA R5..R12 |raw_err| <= 2000");
        }

        ack.echo_seq_low = (uint8_t)(fsm.seq12 & 0xFFU);
        ack.phase_err_ticks = proto_clamp_phase_err_ticks((int32_t)raw_err);
        check(sensor_fsm_on_s_ack(&fsm, &ack, sensor_now + 4000U),
              "piA ACK");
    }

    check(abs_i64(raw_err) <= 200, "piA R12 |raw_err| <= 200");
    check((fsm.drift_ticks_per_cycle >= -12700) &&
          (fsm.drift_ticks_per_cycle <= -12500),
          "piA R12 drift converged near -12600");

    /* 子项 B：-180 ppm (-21600 ticks/30s) 超过单步更新阈值仍可限幅收敛。 */
    sensor_now = 2000000U;
    drift_per_cycle = -21600;
    restore_helper(&fsm, 0x7102U, 1U, 2U, sensor_now);
    prev_sensor_wake = sensor_now;
    relay_now = 15000;
    relay_expected = 0;

    check(sensor_fsm_step(&fsm, sensor_now, 3600000U, &act), "piB r0 step");
    ack.slot_id = 2U;
    ack.echo_seq_low = (uint8_t)(fsm.seq12 & 0xFFU);
    ack.phase_err_ticks = proto_clamp_phase_err_ticks((int32_t)relay_now);
    check(sensor_fsm_on_s_ack(&fsm, &ack, sensor_now + 4000U), "piB r0 ACK");
    check(fsm.drift_ticks_per_cycle == 0, "piB r0 keeps drift at 0");

    for (round_idx = 1U; round_idx <= 8U; round_idx++)
    {
        uint32_t delta_s;

        sensor_now = fsm.next_wake_tick;
        delta_s = TIME_ELAPSED(sensor_now, prev_sensor_wake);
        prev_sensor_wake = sensor_now;
        relay_now += (int64_t)delta_s + drift_per_cycle;
        relay_expected += (int64_t)SENSOR_CYCLE_TICKS;
        raw_err = relay_now - relay_expected;

        check(sensor_fsm_step(&fsm, sensor_now, 3600000U, &act),
              "piB round step");
        ack.echo_seq_low = (uint8_t)(fsm.seq12 & 0xFFU);
        ack.phase_err_ticks = proto_clamp_phase_err_ticks((int32_t)raw_err);
        check(sensor_fsm_on_s_ack(&fsm, &ack, sensor_now + 4000U),
              "piB round ACK");
        if (round_idx == 1U)
        {
            check(fsm.drift_ticks_per_cycle == -8000,
                  "piB R1 clamps drift step to -8000");
        }
    }

    check(abs_i64(raw_err) <= 500, "piB converged |raw_err| <= 500");
    check((fsm.drift_ticks_per_cycle >= -22100) &&
          (fsm.drift_ticks_per_cycle <= -21100),
          "piB drift converged near -21600");

    /* 子项 C：+200 ppm 可达 +24000，且 +-250 ppm 永不超过 +-24000 限幅。 */
    check(SENSOR_DRIFT_CLAMP_TICKS == 24000, "piC drift clamp is 24000");
    sensor_now = 3000000U;
    restore_helper(&fsm, 0x7103U, 1U, 2U, sensor_now);
    ack.slot_id = 2U;
    ack.echo_seq_low = (uint8_t)(fsm.seq12 & 0xFFU);
    ack.phase_err_ticks = 0;
    check(sensor_fsm_on_s_ack(&fsm, &ack, sensor_now + 4000U), "piC warmup");

    for (round_idx = 0U; round_idx < 6U; round_idx++)
    {
        ack.echo_seq_low = (uint8_t)(fsm.seq12 & 0xFFU);
        ack.phase_err_ticks = 24000;
        check(sensor_fsm_on_s_ack(&fsm, &ack, fsm.next_wake_tick + 4000U),
              "piC +200 ppm step");
    }
    check(fsm.drift_ticks_per_cycle == 24000,
          "piC reaches +24000 clamp");

    ack.echo_seq_low = (uint8_t)(fsm.seq12 & 0xFFU);
    ack.phase_err_ticks = 30000;
    check(sensor_fsm_on_s_ack(&fsm, &ack, fsm.next_wake_tick + 4000U),
          "piC +250 ppm step");
    check(fsm.drift_ticks_per_cycle == SENSOR_DRIFT_CLAMP_TICKS,
          "piC clamps at +SENSOR_DRIFT_CLAMP_TICKS");

    fsm.drift_ticks_per_cycle = -22000;
    ack.echo_seq_low = (uint8_t)(fsm.seq12 & 0xFFU);
    ack.phase_err_ticks = -30000;
    check(sensor_fsm_on_s_ack(&fsm, &ack, fsm.next_wake_tick + 4000U),
          "piC -250 ppm step");
    check(fsm.drift_ticks_per_cycle == -SENSOR_DRIFT_CLAMP_TICKS,
          "piC clamps at -SENSOR_DRIFT_CLAMP_TICKS");
}

static void test_regression_l2_drift_feedforward(void)
{
    sensor_fsm_t fsm;
    proto_s_ack_t ack;
    uint32_t l1_wake = 2000000U;
    uint32_t orig_anchor;
    uint32_t expected_l2_1;
    uint32_t expected_l2_2;

    /* 负频偏 -12000：L2 #1 延后 +400，L2 #2 延后 +800。 */
    restore_helper(&fsm, 0x7201U, 1U, 2U, l1_wake);
    orig_anchor = fsm.nominal_l1_sf_anchor_tick;
    fsm.drift_ticks_per_cycle = -12000;

    sensor_fsm_on_tx_timeout(&fsm, l1_wake);
    expected_l2_1 = orig_anchor + SENSOR_SUPERFRAME_TICKS + 400U +
                    SENSOR_L2_TX_OFFSET_TICKS;
    check(fsm.next_wake_tick == expected_l2_1,
          "l2ff neg L2 #1 wake +400");

    sensor_fsm_on_tx_timeout(&fsm, expected_l2_1);
    expected_l2_2 = orig_anchor + (2U * SENSOR_SUPERFRAME_TICKS) + 800U +
                    SENSOR_L2_TX_OFFSET_TICKS;
    check(fsm.next_wake_tick == expected_l2_2,
          "l2ff neg L2 #2 wake +800");

    /* 正频偏 +18000：L2 #1 提前 -600，L2 #2 提前 -1200，次轮 L1 精确推进。 */
    restore_helper(&fsm, 0x7202U, 1U, 2U, l1_wake);
    orig_anchor = fsm.nominal_l1_sf_anchor_tick;
    fsm.drift_ticks_per_cycle = 18000;
    fsm.phase_locked = true;

    sensor_fsm_on_tx_timeout(&fsm, l1_wake);
    expected_l2_1 = orig_anchor + SENSOR_SUPERFRAME_TICKS - 600U +
                    SENSOR_L2_TX_OFFSET_TICKS;
    check(fsm.next_wake_tick == expected_l2_1,
          "l2ff pos L2 #1 wake -600");

    sensor_fsm_on_tx_timeout(&fsm, expected_l2_1);
    expected_l2_2 = orig_anchor + (2U * SENSOR_SUPERFRAME_TICKS) - 1200U +
                    SENSOR_L2_TX_OFFSET_TICKS;
    check(fsm.next_wake_tick == expected_l2_2,
          "l2ff pos L2 #2 wake -1200");

    (void)memset(&ack, 0, sizeof(ack));
    ack.slot_id = 2U;
    ack.echo_seq_low = (uint8_t)(fsm.seq12 & 0xFFU);
    ack.phase_err_ticks = 0;
    check(sensor_fsm_on_s_ack(&fsm, &ack, expected_l2_2 + 4000U),
          "l2ff pos L2 #2 ACK");
    check(fsm.next_wake_tick ==
          (orig_anchor + SENSOR_CYCLE_TICKS - 18000U +
           SENSOR_L1_TX_OFFSET_TICKS),
          "l2ff pos next L1 aligned with -18000 drift");
    check(fsm.drift_ticks_per_cycle == 18000,
          "l2ff pos drift preserved");
}

static void test_regression_saturated_and_miss_phase_lock(void)
{
    sensor_fsm_t fsm;
    sensor_fsm_action_t act;
    proto_s_ack_t ack;
    uint32_t now = 4000000U;

    restore_helper(&fsm, 0x7301U, 1U, 2U, now);
    fsm.drift_ticks_per_cycle = -6000;
    fsm.phase_locked = true;

    /* 注入 INT16_MAX：保持 drift 并清 phase_locked，恢复首帧不污染积分。 */
    (void)memset(&ack, 0, sizeof(ack));
    ack.slot_id = 2U;
    ack.echo_seq_low = (uint8_t)(fsm.seq12 & 0xFFU);
    ack.phase_err_ticks = INT16_MAX;
    check(sensor_fsm_on_s_ack(&fsm, &ack, now + 4000U),
          "satmax ACK accepted");
    check(fsm.drift_ticks_per_cycle == -6000,
          "satmax preserves drift");
    check(!fsm.phase_locked, "satmax clears phase_locked");

    ack.echo_seq_low = (uint8_t)(fsm.seq12 & 0xFFU);
    ack.phase_err_ticks = 7000;
    check(sensor_fsm_on_s_ack(&fsm, &ack, fsm.next_wake_tick + 4000U),
          "satmax recovery ACK");
    check(fsm.drift_ticks_per_cycle == -6000,
          "satmax recovery frame does not pollute drift");
    check(fsm.phase_locked, "satmax recovery restores phase_locked");

    /* 注入 INT16_MIN：保持 drift 并清 phase_locked，恢复首帧不污染积分。 */
    ack.echo_seq_low = (uint8_t)(fsm.seq12 & 0xFFU);
    ack.phase_err_ticks = INT16_MIN;
    check(sensor_fsm_on_s_ack(&fsm, &ack, fsm.next_wake_tick + 4000U),
          "satmin ACK accepted");
    check(fsm.drift_ticks_per_cycle == -6000,
          "satmin preserves drift");
    check(!fsm.phase_locked, "satmin clears phase_locked");

    ack.echo_seq_low = (uint8_t)(fsm.seq12 & 0xFFU);
    ack.phase_err_ticks = 7000;
    check(sensor_fsm_on_s_ack(&fsm, &ack, fsm.next_wake_tick + 4000U),
          "satmin recovery ACK");
    check(fsm.drift_ticks_per_cycle == -6000,
          "satmin recovery frame does not pollute drift");
    check(fsm.phase_locked, "satmin recovery restores phase_locked");

    /* 完整失联 1 轮（L1 + L2#1 + L2#2）：保留 drift 并清 phase_locked。 */
    now = fsm.next_wake_tick;
    sensor_fsm_on_tx_timeout(&fsm, now);
    now = fsm.next_wake_tick;
    sensor_fsm_on_tx_timeout(&fsm, now);
    now = fsm.next_wake_tick;
    sensor_fsm_on_tx_timeout(&fsm, now);
    check(fsm.missed_rounds == 1U, "miss1 sets missed_rounds == 1");
    check(fsm.drift_ticks_per_cycle == -6000, "miss1 preserves drift");
    check(!fsm.phase_locked, "miss1 clears phase_locked");

    ack.echo_seq_low = (uint8_t)(fsm.seq12 & 0xFFU);
    ack.phase_err_ticks = 7000;
    check(sensor_fsm_on_s_ack(&fsm, &ack, fsm.next_wake_tick + 4000U),
          "miss1 recovery ACK");
    check(fsm.drift_ticks_per_cycle == -6000,
          "miss1 recovery frame does not pollute drift");
    check(fsm.phase_locked, "miss1 recovery restores phase_locked");

    /* 稳态欠压跳过：保留 drift 并清 phase_locked。 */
    now = fsm.next_wake_tick;
    check(sensor_fsm_step(&fsm, now, SENSOR_STEADY_MIN_UV - 1U, &act),
          "brownout lock step");
    check(act.type == SENSOR_ACT_SLEEP, "brownout lock sleeps");
    check(fsm.drift_ticks_per_cycle == -6000, "brownout preserves drift");
    check(!fsm.phase_locked, "brownout clears phase_locked");
}

int main(void)
{
    test_init_and_restore_validation();
    test_scenario1_power_gating();
    test_scenario2a_segmented_sniff_tiling();
    test_scenario2b_multi_relay_select_and_join();
    test_scenario2c_join_reject_and_timeout();
    test_scenario3_steady_pi_drift_and_jumps();
    test_scenario4_l2_retry_preserves_seq_and_sample();
    test_scenario5_three_missed_rounds_reacquire();
    test_scenario6_wrap_seq12_and_brownout();
    test_regression_rejoin_flag();
    test_regression_weak_teg_stale_beacon();
    test_regression_retry_l2_brownout_seq12();
    test_regression_boundary_straddling_beacon();
    test_regression_restore_and_missing_sample();
    test_regression_option_a_vdds_thresholds();
    test_regression_pi_warmstart_and_high_drift();
    test_regression_l2_drift_feedforward();
    test_regression_saturated_and_miss_phase_lock();

    printf("sensor_fsm_test: PASS\n");
    return EXIT_SUCCESS;
}
