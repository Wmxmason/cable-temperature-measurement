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
    check(cfg.sensor_id == 0x1001U, "config_init sensor_id");
    check(cfg.vin_min_uv == SENSOR_VIN_MIN_UV_DEFAULT, "config_init vin_min");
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
    check(sensor_fsm_init(&fsm, &cfg, 5000U), "init succeeds");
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
    check(fsm.nominal_l1_sf_anchor_tick == 10000U,
          "restore sets anchor tick");
    check(fsm.next_wake_tick == 10000U,
          "restore sets next_wake_tick");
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
    check(act.rx_window_ms == SENSOR_SNIFF_WIN_QUARTER_MS,
          "s1 uses 250 ms sniff window");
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
            check(act.rx_window_ms == win_ms, "tiling window ms");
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

int main(void)
{
    test_init_and_restore_validation();
    test_scenario1_power_gating();
    test_scenario2a_segmented_sniff_tiling();
    test_scenario2b_multi_relay_select_and_join();
    test_scenario2c_join_reject_and_timeout();

    printf("sensor_fsm_test: PASS\n");
    return EXIT_SUCCESS;
}
