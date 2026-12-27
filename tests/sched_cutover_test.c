#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "sched_cutover.h"

/* 测试 1：静态 SRAM 预算与全接口空指针/越界防御。 */
static void test_sram_and_invalid_args(void)
{
    sched_table_t tbl;
    sched_table_t backup;
    sched_cutover_ctrl_t ctrl;
    uint16_t gslot = 0U;
    uint8_t min_dist = 0U;
    uint8_t ch = 0U;
    uint8_t ver = 0U;

    printf("sizeof(sched_cutover_ctrl_t) = %lu bytes (budget %u bytes)\n",
           (unsigned long)sizeof(sched_cutover_ctrl_t),
           (unsigned)SCHED_SRAM_BUDGET_BYTES);
    printf("sizeof(sched_table_t)        = %lu bytes\n",
           (unsigned long)sizeof(sched_table_t));
    printf("sizeof(sched_neighbor_t)     = %lu bytes\n",
           (unsigned long)sizeof(sched_neighbor_t));

    assert(sizeof(sched_cutover_ctrl_t) <= SCHED_SRAM_BUDGET_BYTES);

    /* 非法 M（2 与 7）。 */
    assert(sched_hop_phase(0U, 2U) == SCHED_INVALID_PHASE);
    assert(sched_hop_phase(0U, 7U) == SCHED_INVALID_PHASE);
    assert(sched_hop_channel(0U, 2U) == SCHED_INVALID_CHANNEL);
    assert(sched_hop_channel(0U, 7U) == SCHED_INVALID_CHANNEL);
    assert(!sched_verify_isolation(2U, 32U, &min_dist));
    assert(!sched_verify_isolation(7U, 32U, &min_dist));
    assert(!sched_verify_isolation(6U, 0U, &min_dist));

    /* 空指针与非法构建参数。 */
    assert(!sched_calc_global_slot(0U, 0U, NULL));
    assert(!sched_build_node_table(0U, 6U, 0U, false, 1U, 2U, true, NULL));
    assert(!sched_build_node_table((uint8_t)(PROTO_SCHED_VER_MAX + 1U),
                                    6U, 0U, false, 1U, 2U, true, &tbl));
    assert(!sched_build_node_table(0U, 2U, 0U, false, 1U, 2U, true, &tbl));
    assert(!sched_build_node_table(0U, 7U, 0U, false, 1U, 2U, true, &tbl));
    assert(!sched_build_node_table(0U, 6U, 0U, true, 1U, 2U, true, &tbl));
    assert(!sched_build_node_table(0U, 6U, 255U, true, 1U, 2U, true, &tbl));

    assert(sched_query_slot_role(NULL, 0U, 0U, false, &ch) == SCHED_ROLE_IDLE);
    assert(ch == SCHED_INVALID_CHANNEL);

    assert(sched_build_node_table(1U, 6U, 0U, false, 1U, 2U, true, &tbl));
    assert(!sched_ctrl_init(NULL, 100U, -102, -90, &tbl, 200U));
    assert(!sched_ctrl_init(&ctrl, 100U, -102, -90, NULL, 200U));
    assert(!sched_ctrl_init(&ctrl, 100U, -89, -90, &tbl, 200U));

    backup = tbl;
    backup.valid = false;
    assert(!sched_ctrl_init(&ctrl, 100U, -102, -90, &backup, 200U));

    assert(sched_ctrl_init(&ctrl, 100U, -102, -90, &tbl, 200U));
    assert(!sched_ctrl_record_neighbor_rssi(NULL, 101U, 1U, -95));
    assert(!sched_ctrl_record_neighbor_rssi(&ctrl, 100U, 1U, -95));
    assert(sched_ctrl_recommend_reuse_m(NULL) == SCHED_M_DEFAULT);
    assert(!sched_ctrl_stage_backup(NULL, &backup, 10U, 30U, 100U, 1U));
    assert(!sched_ctrl_stage_follower_backup(NULL, &backup, 10U, 30U, 100U));
    assert(!sched_ctrl_on_sched_ready(NULL, 0U, 2U, 10U));
    assert(!sched_ctrl_commit_backup(NULL, 2U, 10U));
    assert(!sched_ctrl_renew_lease(NULL, 1U, 300U));
    assert(!sched_ctrl_step_sf(NULL, 10U));
    assert(!sched_ctrl_tx_permitted(NULL, 10U, &ver));
    assert(!sched_ctrl_on_rx_sched_ver(NULL, 1U));
    assert(!sched_calc_global_slot(0U, 30U, &gslot));
    sched_ctrl_on_bypass_sustained(NULL, true);
    sched_ctrl_clear_recompute_flag(NULL);
    sched_ctrl_neighbor_tick(NULL, 10U);
}

/* 测试 2：参数化宽间隔隔离、840 槽周期映射与零等待流水线/S1 旁路。 */
static void test_wide_spacing_and_slots(void)
{
    uint8_t m;
    uint8_t min_dist;
    uint32_t sf;
    uint8_t p_slot;
    uint8_t seen[SCHED_SLOTS_PER_CYCLE];
    uint16_t expected_slot;
    uint16_t gslot;
    sched_table_t node_a;
    sched_table_t node_b;
    sched_table_t node_c;
    sched_table_t node_no_byp;
    uint8_t ch_a;
    uint8_t ch_b;
    uint8_t ch_c;
    uint32_t checked_tx_slots;

    /* 32 跳链穷举验证 M=3..6 精确隔离距离 12/16/20/24 跳。 */
    for (m = SCHED_M_MIN; m <= SCHED_M_MAX; m++)
    {
        min_dist = 0U;
        assert(sched_verify_isolation(m, 32U, &min_dist));
        assert(min_dist == (uint8_t)(4U * m));

        min_dist = 0U;
        assert(sched_verify_isolation(m, (uint8_t)(4U * m), &min_dist));
        assert(min_dist == 0xFFU);

        min_dist = 0U;
        assert(sched_verify_isolation(m, (uint8_t)(4U * m + 1U), &min_dist));
        assert(min_dist == (uint8_t)(4U * m));
    }

    /* 完整 30 超帧周期 0..839 连续无重复无空洞。 */
    (void)memset(seen, 0, sizeof(seen));
    expected_slot = 0U;
    for (sf = 0U; sf < PROTO_SUPERFRAMES_PER_CYCLE; sf++)
    {
        uint8_t limit = ((sf % 3U) == 2U)
                        ? SCHED_SLOTS_PER_WBYP_SF
                        : SCHED_SLOTS_PER_NORMAL_SF;

        for (p_slot = 0U; p_slot < SCHED_SLOTS_PER_NORMAL_SF; p_slot++)
        {
            bool ok = sched_calc_global_slot(sf, p_slot, &gslot);
            if (p_slot < limit)
            {
                assert(ok);
                assert(gslot == expected_slot);
                assert(gslot < SCHED_SLOTS_PER_CYCLE);
                assert(seen[gslot] == 0U);
                seen[gslot] = 1U;
                expected_slot = (uint16_t)(expected_slot + 1U);
            }
            else
            {
                assert(!ok);
            }
        }
        assert(!sched_calc_global_slot(sf, 30U, &gslot));
    }
    assert(expected_slot == SCHED_SLOTS_PER_CYCLE);

    /* 跨周期回绕一致。 */
    assert(sched_calc_global_slot(30U, 0U, &gslot));
    assert(gslot == 0U);

    /* 验证正常零等待流水线与 S1 旁路免改表接收（A->B->C）。 */
    assert(sched_build_node_table(1U, 6U, 0U, false, 11U, 12U, true, &node_a));
    assert(sched_build_node_table(1U, 6U, 1U, true, 12U, 13U, true, &node_b));
    assert(sched_build_node_table(1U, 6U, 2U, true, 13U, 14U, true, &node_c));

    checked_tx_slots = 0U;
    for (p_slot = 0U; p_slot < 24U; p_slot++)
    {
        sched_slot_role_t role_a = sched_query_slot_role(&node_a, 0U, p_slot,
                                                         false, &ch_a);
        sched_slot_role_t role_b = sched_query_slot_role(&node_b, 0U, p_slot,
                                                         false, &ch_b);
        sched_slot_role_t role_c = sched_query_slot_role(&node_c, 0U, p_slot,
                                                         false, &ch_c);

        if (role_a == SCHED_ROLE_TX_PRIMARY)
        {
            uint8_t ch_b_next = 0U;
            assert(role_b == SCHED_ROLE_RX_UPSTREAM);
            assert(ch_a == ch_b);
            assert(sched_query_slot_role(&node_b, 0U, (uint8_t)(p_slot + 1U),
                                         false, &ch_b_next)
                   == SCHED_ROLE_TX_PRIMARY);
            checked_tx_slots++;
        }

        /* 开启 S1 旁路：A 在原主路槽静默，在 B->C 槽与 C 同信道通信。 */
        role_a = sched_query_slot_role(&node_a, 0U, p_slot, true, &ch_a);
        if (role_b == SCHED_ROLE_TX_PRIMARY)
        {
            assert(role_a == SCHED_ROLE_TX_BYPASS_S1);
            assert(role_c == SCHED_ROLE_RX_UPSTREAM);
            assert(ch_a == ch_b);
            assert(ch_a == ch_c);
        }
        else
        {
            assert(role_a != SCHED_ROLE_TX_PRIMARY);
            assert(role_a != SCHED_ROLE_TX_BYPASS_S1);
        }
    }
    assert(checked_tx_slots == 4U);

    /* W_byp 窗口查询验证。 */
    assert(sched_query_slot_role(&node_a, 2U, 24U, false, &ch_a)
           == SCHED_ROLE_WBYP);
    assert(ch_a == SCHED_INVALID_CHANNEL);
    assert(sched_query_slot_role(&node_a, 2U, 29U, true, &ch_a)
           == SCHED_ROLE_WBYP);
    assert(ch_a == SCHED_INVALID_CHANNEL);

    /* 无旁路目标但置 S1 激活时，原主路 TX 须静默。 */
    assert(sched_build_node_table(1U, 6U, 0U, false, 11U, 0U, false,
                                  &node_no_byp));
    assert(sched_query_slot_role(&node_no_byp, 0U, 0U, false, &ch_a)
           == SCHED_ROLE_TX_PRIMARY);
    assert(sched_query_slot_role(&node_no_byp, 0U, 0U, true, &ch_a)
           == SCHED_ROLE_IDLE);
}

/* 测试 3：C/U 双图 RSSI 整数均值、推荐 M、老化清理与 60 s 持续旁路。 */
static void test_neighbor_cu_graph_and_recompute(void)
{
    sched_table_t init_tbl;
    sched_cutover_ctrl_t ctrl;
    size_t i;

    assert(sched_build_node_table(1U, 6U, 0U, false, 11U, 12U, true,
                                  &init_tbl));
    assert(sched_ctrl_init(&ctrl, 10U,
                           SCHED_WEAK_RSSI_THR_DEFAULT,
                           SCHED_STRONG_RSSI_THR_DEFAULT,
                           &init_tbl, 500U));

    /* 空邻域表默认推荐 M=6。 */
    assert(sched_ctrl_recommend_reuse_m(&ctrl) == SCHED_M_DEFAULT);
    assert(!ctrl.recompute_needed);

    /* 弱于 C 门限（-103 < -102）的新邻居不应触发重算。 */
    assert(sched_ctrl_record_neighbor_rssi(&ctrl, 20U, 4U, -103));
    assert(!ctrl.recompute_needed);
    assert(sched_ctrl_recommend_reuse_m(&ctrl) == SCHED_M_DEFAULT);

    /* 再次采样 (-103 + -99) / 2 = -101 >= -102，跨门限入 C 触发重算。 */
    assert(sched_ctrl_record_neighbor_rssi(&ctrl, 20U, 1U, -99));
    assert(ctrl.neighbors[0].sample_count == 2U);
    assert(ctrl.neighbors[0].avg_rssi_dbm == -101);
    assert(ctrl.neighbors[0].in_weak_c);
    assert(!ctrl.neighbors[0].in_strong_u);
    assert(ctrl.recompute_needed);
    assert(ctrl.recompute_reason == SCHED_RECOMPUTE_GRAPH_CHANGE);
    assert(sched_ctrl_recommend_reuse_m(&ctrl) == 3U);
    sched_ctrl_clear_recompute_flag(&ctrl);
    assert(!ctrl.recompute_needed);
    assert(ctrl.recompute_reason == SCHED_RECOMPUTE_NONE);

    /* 跳距 2/3/4 依次推荐 M=4/5/6，强于 -90 dBm 入 U 图。 */
    assert(sched_ctrl_record_neighbor_rssi(&ctrl, 21U, 2U, -90));
    assert(ctrl.neighbors[1].in_weak_c);
    assert(ctrl.neighbors[1].in_strong_u);
    assert(sched_ctrl_recommend_reuse_m(&ctrl) == 4U);
    sched_ctrl_clear_recompute_flag(&ctrl);

    assert(sched_ctrl_record_neighbor_rssi(&ctrl, 22U, 3U, -95));
    assert(sched_ctrl_recommend_reuse_m(&ctrl) == 5U);
    sched_ctrl_clear_recompute_flag(&ctrl);

    assert(sched_ctrl_record_neighbor_rssi(&ctrl, 23U, 4U, -102));
    assert(sched_ctrl_recommend_reuse_m(&ctrl) == 6U);
    sched_ctrl_clear_recompute_flag(&ctrl);

    /* 持续旁路 60 秒触发重算。 */
    sched_ctrl_on_bypass_sustained(&ctrl, false);
    assert(!ctrl.recompute_needed);
    sched_ctrl_on_bypass_sustained(&ctrl, true);
    assert(ctrl.recompute_needed);
    assert(ctrl.recompute_reason == SCHED_RECOMPUTE_BYPASS_60S);
    sched_ctrl_clear_recompute_flag(&ctrl);

    /* 推进 179 秒未过期；再推进 1 秒达 180 秒清理并触发图变化。 */
    sched_ctrl_neighbor_tick(&ctrl, 179U);
    assert(!ctrl.recompute_needed);
    assert(ctrl.neighbors[0].valid);
    sched_ctrl_neighbor_tick(&ctrl, 1U);
    assert(ctrl.recompute_needed);
    assert(ctrl.recompute_reason == SCHED_RECOMPUTE_GRAPH_CHANGE);
    for (i = 0U; i < SCHED_MAX_NEIGHBORS; i++)
    {
        assert(!ctrl.neighbors[i].valid);
    }
    assert(sched_ctrl_recommend_reuse_m(&ctrl) == SCHED_M_DEFAULT);
    sched_ctrl_clear_recompute_flag(&ctrl);

    /* 满表（8 项）淘汰最老项验证。 */
    for (i = 0U; i < SCHED_MAX_NEIGHBORS; i++)
    {
        assert(sched_ctrl_record_neighbor_rssi(&ctrl, (uint16_t)(30U + i),
                                               1U, -85));
        sched_ctrl_neighbor_tick(&ctrl, 10U);
    }
    sched_ctrl_clear_recompute_flag(&ctrl);
    assert(sched_ctrl_record_neighbor_rssi(&ctrl, 99U, 2U, -110));
    assert(ctrl.recompute_needed);
    assert(ctrl.recompute_reason == SCHED_RECOMPUTE_GRAPH_CHANGE);
    assert(!ctrl.neighbors[0].in_weak_c);
    assert(ctrl.neighbors[0].neighbor_id == 99U);
}

/* 测试 4：两阶段原子排班热切换成功路径（M=6 -> M=4）。 */
static void test_cutover_commit_happy_path(void)
{
    sched_table_t tbl_v1;
    sched_table_t tbl_v2;
    sched_cutover_ctrl_t ctrl;
    uint8_t ver = 0U;

    assert(sched_build_node_table(1U, 6U, 1U, true, 12U, 13U, true, &tbl_v1));
    assert(sched_build_node_table(2U, 4U, 1U, true, 12U, 13U, true, &tbl_v2));
    assert(sched_ctrl_init(&ctrl, 11U, -102, -90, &tbl_v1, 400U));
    sched_ctrl_on_bypass_sustained(&ctrl, true);

    /* 异常挂装参数防御。 */
    assert(!sched_ctrl_stage_backup(&ctrl, &tbl_v1, 100U, 130U, 300U, 0x07U));
    assert(!sched_ctrl_stage_backup(&ctrl, &tbl_v2, 100U, 114U, 300U, 0x07U));
    assert(!sched_ctrl_stage_backup(&ctrl, &tbl_v2, 100U, 130U, 129U, 0x07U));
    assert(!sched_ctrl_stage_backup(&ctrl, &tbl_v2, 100U, 130U, 300U, 0x00U));

    /* 合法挂装：now=100, act=130, backup_lease=300, mask=0x07。 */
    assert(sched_ctrl_stage_backup(&ctrl, &tbl_v2, 100U, 130U, 300U, 0x07U));
    assert(ctrl.cutover_state == SCHED_CUTOVER_STAGED);
    assert(ctrl.lease_until_sf == 129U);

    /* STAGED 期重复挂装与非协调者接口拒绝；旧表续租强制钳位 <= 129。 */
    assert(!sched_ctrl_stage_backup(&ctrl, &tbl_v2, 101U, 140U, 300U, 0x07U));
    assert(!sched_ctrl_stage_follower_backup(&ctrl, &tbl_v2, 101U, 140U, 300U));
    assert(!sched_ctrl_commit_backup(&ctrl, 2U, 115U));
    assert(!sched_ctrl_renew_lease(&ctrl, 2U, 500U));
    assert(sched_ctrl_renew_lease(&ctrl, 1U, 500U));
    assert(ctrl.lease_until_sf == 129U);

    /* 错误节点位/错误版本拒收。 */
    assert(!sched_ctrl_on_sched_ready(&ctrl, 32U, 2U, 115U));
    assert(!sched_ctrl_on_sched_ready(&ctrl, 0U, 1U, 115U));

    /* 在 act_sf - 10 = 120 之前收齐 3 个法定回执。 */
    assert(!sched_ctrl_on_sched_ready(&ctrl, 0U, 2U, 115U));
    assert(ctrl.cutover_state == SCHED_CUTOVER_STAGED);
    assert(!sched_ctrl_on_sched_ready(&ctrl, 1U, 2U, 118U));
    assert(ctrl.cutover_state == SCHED_CUTOVER_STAGED);
    assert(sched_ctrl_on_sched_ready(&ctrl, 2U, 2U, 119U));
    assert(ctrl.cutover_state == SCHED_CUTOVER_COMMITTED);

    /* COMMITTED 期旧表续租仍强制钳位 <= 129。 */
    assert(sched_ctrl_renew_lease(&ctrl, 1U, 600U));
    assert(ctrl.lease_until_sf == 129U);

    /* sf=129 仍运行 ver=1；sf=130 原子切换至 ver=2, M=4, lease=300。 */
    assert(!sched_ctrl_step_sf(&ctrl, 129U));
    assert(sched_ctrl_tx_permitted(&ctrl, 129U, &ver));
    assert(ver == 1U);
    assert(ctrl.active.reuse_m == 6U);

    assert(sched_ctrl_step_sf(&ctrl, 130U));
    assert(ctrl.cutover_state == SCHED_CUTOVER_IDLE);
    assert(ctrl.active.sched_ver == 2U);
    assert(ctrl.active.reuse_m == 4U);
    assert(!ctrl.backup.valid);
    assert(ctrl.lease_until_sf == 300U);
    assert(ctrl.cutover_commit_count == 1U);
    assert(!ctrl.recompute_needed);
    assert(ctrl.recompute_reason == SCHED_RECOMPUTE_NONE);
    assert(sched_ctrl_tx_permitted(&ctrl, 130U, &ver));
    assert(ver == 2U);
}

/* 测试 5：法定回执超期（act_sf - 10）原子回滚中止。 */
static void test_cutover_timeout_abort(void)
{
    sched_table_t tbl_v1;
    sched_table_t tbl_v2;
    sched_cutover_ctrl_t ctrl;
    uint8_t ver = 0U;

    assert(sched_build_node_table(1U, 6U, 0U, false, 11U, 12U, true, &tbl_v1));
    assert(sched_build_node_table(2U, 4U, 0U, false, 11U, 12U, true, &tbl_v2));
    assert(sched_ctrl_init(&ctrl, 10U, -102, -90, &tbl_v1, 300U));

    assert(sched_ctrl_stage_backup(&ctrl, &tbl_v2, 100U, 130U, 400U, 0x07U));
    assert(!sched_ctrl_on_sched_ready(&ctrl, 0U, 2U, 110U));
    assert(!sched_ctrl_on_sched_ready(&ctrl, 1U, 2U, 119U));

    /* 到达截止帧 120：迟到回执被拒，step_sf 原子回滚至 IDLE。 */
    assert(!sched_ctrl_on_sched_ready(&ctrl, 2U, 2U, 120U));
    assert(!sched_ctrl_step_sf(&ctrl, 120U));
    assert(ctrl.cutover_state == SCHED_CUTOVER_IDLE);
    assert(!ctrl.backup.valid);
    assert(ctrl.active.sched_ver == 1U);
    assert(ctrl.cutover_abort_count == 1U);
    assert(ctrl.lease_until_sf == 129U);

    /* 回滚后处于 IDLE，允许协调者续租旧表。 */
    assert(sched_ctrl_renew_lease(&ctrl, 1U, 250U));
    assert(ctrl.lease_until_sf == 250U);
    assert(sched_ctrl_tx_permitted(&ctrl, 130U, &ver));
    assert(ver == 1U);
}

/* 测试 6：逐帧多节点热切换闭环（协调者+非协调者）、防混发与回绕。 */
static void test_single_version_lease_and_wraparound(void)
{
    sched_table_t tbl_v1;
    sched_table_t tbl_v2;
    sched_cutover_ctrl_t nodes[4];
    size_t i;
    uint8_t ver = 0U;
    uint32_t sf;
    uint32_t now_sf;
    uint32_t act_sf;
    uint32_t backup_lease;

    assert(sched_build_node_table(1U, 6U, 0U, false, 11U, 12U, true, &tbl_v1));
    assert(sched_build_node_table(2U, 5U, 0U, false, 11U, 12U, true, &tbl_v2));

    /* node[0] 为协调者，node[1..2] 为正常非协调者，node[3] 为掉队节点。 */
    for (i = 0U; i < 4U; i++)
    {
        assert(sched_ctrl_init(&nodes[i], (uint16_t)(10U + i), -102, -90,
                               &tbl_v1, 500U));
    }
    assert(sched_ctrl_stage_backup(&nodes[0], &tbl_v2,
                                   170U, 200U, 600U, 0x07U));
    assert(nodes[0].is_quorum_coordinator);
    for (i = 1U; i < 4U; i++)
    {
        assert(sched_ctrl_stage_follower_backup(&nodes[i], &tbl_v2,
                                                170U, 200U, 600U));
        assert(!nodes[i].is_quorum_coordinator);
        assert(!sched_ctrl_on_sched_ready(&nodes[i], 0U, 2U, 180U));
    }
    assert(!sched_ctrl_commit_backup(&nodes[0], 2U, 180U));

    /* 逐超帧推进 sf=170..205，断言任意超帧零双版本混发。 */
    for (sf = 170U; sf <= 205U; sf++)
    {
        bool saw_v1 = false;
        bool saw_v2 = false;

        if (sf == 185U)
        {
            assert(!sched_ctrl_on_sched_ready(&nodes[0], 0U, 2U, sf));
        }
        else if (sf == 187U)
        {
            assert(!sched_ctrl_on_sched_ready(&nodes[0], 1U, 2U, sf));
        }
        else if (sf == 189U)
        {
            assert(sched_ctrl_on_sched_ready(&nodes[0], 2U, 2U, sf));
        }
        else if (sf == 195U)
        {
            /* 已越过 act_sf-10=190 的 step_sf，非协调者仍处于提交窗口。 */
            assert(nodes[1].cutover_state == SCHED_CUTOVER_STAGED);
            assert(nodes[2].cutover_state == SCHED_CUTOVER_STAGED);
            assert(sched_ctrl_commit_backup(&nodes[1], 2U, sf));
            assert(sched_ctrl_commit_backup(&nodes[2], 2U, sf));
        }
        else
        {
            /* 无额外事件。 */
        }

        for (i = 0U; i < 4U; i++)
        {
            bool switched = sched_ctrl_step_sf(&nodes[i], sf);
            if ((sf == 200U) && (i < 3U))
            {
                assert(switched);
                assert(!nodes[i].is_quorum_coordinator);
            }
            else
            {
                assert(!switched);
            }

            if (sched_ctrl_tx_permitted(&nodes[i], sf, &ver))
            {
                if (ver == 1U)
                {
                    saw_v1 = true;
                }
                else if (ver == 2U)
                {
                    saw_v2 = true;
                }
                else
                {
                    assert(false);
                }
            }
        }

        /* 任意超帧不得同时出现 ver=1 与 ver=2 发射许可。 */
        assert(!(saw_v1 && saw_v2));

        if (sf < 200U)
        {
            assert(saw_v1 && (!saw_v2));
            for (i = 0U; i < 4U; i++)
            {
                assert(sched_ctrl_tx_permitted(&nodes[i], sf, &ver));
                assert(ver == 1U);
            }
        }
        else
        {
            assert((!saw_v1) && saw_v2);
            for (i = 0U; i < 3U; i++)
            {
                assert(sched_ctrl_tx_permitted(&nodes[i], sf, &ver));
                assert(ver == 2U);
            }
            assert(!sched_ctrl_tx_permitted(&nodes[3], sf, &ver));
        }
    }

    assert(nodes[3].cutover_state == SCHED_CUTOVER_IDLE);
    assert(nodes[3].cutover_abort_count == 1U);
    assert(nodes[3].active.sched_ver == 1U);
    assert(!sched_ctrl_commit_backup(&nodes[3], 2U, 200U));

    /* 掉队节点若滞后续租后误听见 ver=2，立即吊销租约硬静默。 */
    assert(sched_ctrl_renew_lease(&nodes[3], 1U, 300U));
    assert(sched_ctrl_tx_permitted(&nodes[3], 200U, &ver));
    assert(sched_ctrl_on_rx_sched_ver(&nodes[3], 1U));
    assert(!sched_ctrl_on_rx_sched_ver(&nodes[3], 2U));
    assert(!nodes[3].lease_valid);
    assert(nodes[3].version_mismatch_muted);
    assert(!sched_ctrl_tx_permitted(&nodes[3], 200U, &ver));

    /* uint32_t 跨零回绕边界验证。 */
    now_sf = 0xFFFFFFF0U;
    act_sf = 0x00000010U;
    backup_lease = 0x00000100U;
    assert(sched_ctrl_init(&nodes[0], 10U, -102, -90, &tbl_v1, 0x00000200U));
    assert(sched_ctrl_stage_backup(&nodes[0], &tbl_v2,
                                   now_sf, act_sf, backup_lease, 0x07U));
    assert(nodes[0].lease_until_sf == 0x0000000FU);
    assert(sched_ctrl_renew_lease(&nodes[0], 1U, 0x00000300U));
    assert(nodes[0].lease_until_sf == 0x0000000FU);

    /* deadline = act_sf - 10 = 0x00000006U。 */
    assert(!sched_ctrl_on_sched_ready(&nodes[0], 0U, 2U, 0xFFFFFFF8U));
    assert(!sched_ctrl_on_sched_ready(&nodes[0], 1U, 2U, 0x00000000U));
    assert(!sched_ctrl_on_sched_ready(&nodes[0], 2U, 2U, 0x00000006U));
    assert(sched_ctrl_on_sched_ready(&nodes[0], 2U, 2U, 0x00000005U));
    assert(nodes[0].cutover_state == SCHED_CUTOVER_COMMITTED);

    assert(!sched_ctrl_step_sf(&nodes[0], 0x0000000FU));
    assert(sched_ctrl_tx_permitted(&nodes[0], 0xFFFFFFFFU, &ver));
    assert(ver == 1U);
    assert(sched_ctrl_tx_permitted(&nodes[0], 0x0000000FU, &ver));
    assert(ver == 1U);

    assert(sched_ctrl_step_sf(&nodes[0], 0x00000010U));
    assert(sched_ctrl_tx_permitted(&nodes[0], 0x00000010U, &ver));
    assert(ver == 2U);
    assert(sched_ctrl_tx_permitted(&nodes[0], 0x00000100U, &ver));
    assert(ver == 2U);
    assert(!sched_ctrl_tx_permitted(&nodes[0], 0x00000101U, &ver));
}

/* 测试 7：renew_lease 单调保护、neighbor_tick 防溢出与样本计数饱和缩放。 */
static void test_renew_monotonic_and_tick_overflow(void)
{
    sched_table_t tbl_v1;
    sched_cutover_ctrl_t ctrl;
    uint8_t ver = 0U;

    assert(sched_build_node_table(1U, 6U, 0U, false, 11U, 12U, true, &tbl_v1));
    assert(sched_ctrl_init(&ctrl, 10U, -102, -90, &tbl_v1, 500U));

    /* IDLE 态持有有效租约 500：乱序旧租约 200 不得倒退。 */
    assert(sched_ctrl_renew_lease(&ctrl, 1U, 200U));
    assert(ctrl.lease_until_sf == 500U);
    assert(sched_ctrl_tx_permitted(&ctrl, 250U, &ver));
    assert(ver == 1U);

    /* 跨零回绕态单调保护：lease=0x00000010U 拒退至旧 0xFFFFFFF0U。 */
    assert(sched_ctrl_init(&ctrl, 10U, -102, -90, &tbl_v1, 0x00000010U));
    assert(sched_ctrl_renew_lease(&ctrl, 1U, 0xFFFFFFF0U));
    assert(ctrl.lease_until_sf == 0x00000010U);
    assert(sched_ctrl_renew_lease(&ctrl, 1U, 0x00000020U));
    assert(ctrl.lease_until_sf == 0x00000020U);

    /* 被版本冲突静默后，renew_lease 须允许写入新租约恢复发射。 */
    assert(!sched_ctrl_on_rx_sched_ver(&ctrl, 2U));
    assert(!ctrl.lease_valid);
    assert(ctrl.version_mismatch_muted);
    assert(sched_ctrl_renew_lease(&ctrl, 1U, 0x00000018U));
    assert(ctrl.lease_valid);
    assert(!ctrl.version_mismatch_muted);
    assert(ctrl.lease_until_sf == 0x00000018U);
    assert(sched_ctrl_tx_permitted(&ctrl, 0x00000018U, &ver));

    /* neighbor_tick 超大 delta_sec 防 uint32 加法回绕。 */
    assert(sched_ctrl_record_neighbor_rssi(&ctrl, 42U, 2U, -92));
    sched_ctrl_clear_recompute_flag(&ctrl);
    sched_ctrl_neighbor_tick(&ctrl, 100U);
    assert(ctrl.neighbors[0].valid);
    assert(ctrl.neighbors[0].age_sec == 100U);
    sched_ctrl_neighbor_tick(&ctrl, UINT32_MAX - 50U);
    assert(!ctrl.neighbors[0].valid);
    assert(ctrl.recompute_needed);
    assert(ctrl.recompute_reason == SCHED_RECOMPUTE_GRAPH_CHANGE);

    /* sample_count == UINT16_MAX 时不溢出且均值连续正确。 */
    sched_ctrl_clear_recompute_flag(&ctrl);
    assert(sched_ctrl_record_neighbor_rssi(&ctrl, 55U, 1U, -90));
    ctrl.neighbors[0].sample_count = UINT16_MAX;
    ctrl.neighbors[0].avg_rssi_dbm = -94;
    ctrl.neighbors[0].rssi_sum_dbm = (int32_t)(-94) * (int32_t)UINT16_MAX;
    assert(sched_ctrl_record_neighbor_rssi(&ctrl, 55U, 1U, -90));
    assert(ctrl.neighbors[0].sample_count == 2U);
    assert(ctrl.neighbors[0].rssi_sum_dbm == -184);
    assert(ctrl.neighbors[0].avg_rssi_dbm == -92);
}

int main(void)
{
    test_sram_and_invalid_args();
    test_wide_spacing_and_slots();
    test_neighbor_cu_graph_and_recompute();
    test_cutover_commit_happy_path();
    test_cutover_timeout_abort();
    test_single_version_lease_and_wraparound();
    test_renew_monotonic_and_tick_overflow();
    printf("sched_cutover_test: ALL PASS\n");
    return 0;
}
