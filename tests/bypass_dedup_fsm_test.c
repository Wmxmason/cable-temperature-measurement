#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "bypass_dedup_fsm.h"

#define TEST_PRIMARY_DST  0x0002U                                              /* 常规下一跳 B */
#define TEST_BYPASS_DST   0x0003U                                              /* 旁路下一跳 C */
#define TEST_STRONG_THR   (-90)                                                /* 强链路门限（dBm） */

static int g_failures = 0;

#define CHECK(cond, msg)                                                       \
    do                                                                         \
    {                                                                          \
        if (!(cond))                                                           \
        {                                                                      \
            (void)fprintf(stderr, "FAIL line %d: %s\n", __LINE__, (msg));      \
            g_failures++;                                                      \
        }                                                                      \
    } while (0)

static proto_record_t make_rec(uint16_t area_id,
                               uint16_t sensor_id,
                               uint16_t seq12)
{
    proto_record_t rec;

    rec.area_id = area_id;
    rec.sensor_id = sensor_id;
    rec.temp_centi_c = 2500;
    rec.hum_centi_pct = 5000U;
    rec.seq12 = seq12;
    rec.age4 = 0U;
    return rec;
}

static proto_agg_data_t make_agg(uint16_t hop_src,
                                 uint16_t hop_dst,
                                 uint8_t batch_seq,
                                 uint8_t count)
{
    proto_agg_data_t frame;

    (void)memset(&frame, 0, sizeof(frame));
    frame.hop_src = hop_src;
    frame.hop_dst = hop_dst;
    frame.batch_seq = batch_seq;
    frame.record_count = count;
    return frame;
}

static void enter_s1_bypass(bypass_dedup_fsm_t *fsm)
{
    CHECK(!bypass_fsm_on_tx_timeout(fsm), "timeout 1 stays normal");
    CHECK(!bypass_fsm_on_tx_timeout(fsm), "timeout 2 stays normal");
    CHECK(bypass_fsm_on_tx_timeout(fsm), "timeout 3 enters S1 bypass");
    CHECK(bypass_fsm_tx_state(fsm) == BYPASS_TX_S1_50K, "state is S1_50K");
}

static void test_sizes_and_defensive_api(void)
{
    bypass_dedup_fsm_t fsm;
    proto_agg_data_t frame;
    proto_record_t out[PROTO_AGG_MAX_RECORDS_50K];
    uint8_t out_n = 99U;
    bool batch_dup = true;

    (void)printf("sizeof(bypass_dedup_fsm_t)   = %u (budget <= %u)\n",
                 (unsigned)sizeof(bypass_dedup_fsm_t),
                 (unsigned)BYPASS_SRAM_BUDGET_BYTES);
    (void)printf("sizeof(bypass_dedup_entry_t) = %u (expected 6)\n",
                 (unsigned)sizeof(bypass_dedup_entry_t));
    (void)printf("sizeof(bypass_src_track_t)   = %u (expected 4)\n",
                 (unsigned)sizeof(bypass_src_track_t));

    CHECK(sizeof(bypass_dedup_fsm_t) <= BYPASS_SRAM_BUDGET_BYTES,
          "fsm fits SRAM budget");
    CHECK(sizeof(bypass_dedup_entry_t) == 6U, "dedup entry is 6 bytes");
    CHECK(sizeof(bypass_src_track_t) == 4U, "src track entry is 4 bytes");

    /* 空指针安全防御。 */
    CHECK(!bypass_fsm_init(NULL, 1U, 2U, true, -90), "init NULL rejected");
    bypass_fsm_set_targets(NULL, 1U, 2U, true);
    CHECK(bypass_fsm_tx_state(NULL) == BYPASS_TX_NORMAL, "tx_state NULL");
    CHECK(!bypass_fsm_is_bypass_active(NULL), "is_bypass NULL");
    CHECK(!bypass_fsm_use_lrm(NULL), "use_lrm NULL");
    CHECK(bypass_fsm_active_dst(NULL) == 0U, "active_dst NULL");
    CHECK(!bypass_fsm_sustained_60s(NULL), "sustained_60s NULL");
    CHECK(!bypass_fsm_probe_due(NULL), "probe_due NULL");
    bypass_fsm_on_tx_ack(NULL, PROTO_FLOW_OK);
    CHECK(!bypass_fsm_on_tx_timeout(NULL), "timeout NULL");
    CHECK(!bypass_fsm_on_s1_lbt_busy(NULL), "lbt_busy NULL");
    CHECK(!bypass_fsm_on_link_probe_reply(NULL, -80, -80, false),
          "probe_reply NULL");
    bypass_fsm_on_link_probe_timeout(NULL);
    CHECK(!bypass_fsm_try_switchback(NULL, false), "try_switchback NULL");
    bypass_fsm_tick(NULL, 10U);

    CHECK(bypass_fsm_init(&fsm, TEST_PRIMARY_DST, TEST_BYPASS_DST, true,
                          TEST_STRONG_THR), "init ok");
    frame = make_agg(0x10U, 0x01U, 1U, 1U);
    frame.records[0] = make_rec(1U, 1U, 1U);

    CHECK(!bypass_dedup_filter_rx(NULL, &frame, out, &out_n, &batch_dup),
          "filter NULL fsm");
    CHECK(!bypass_dedup_filter_rx(&fsm, NULL, out, &out_n, &batch_dup),
          "filter NULL frame");
    CHECK(!bypass_dedup_filter_rx(&fsm, &frame, NULL, &out_n, &batch_dup),
          "filter NULL out");
    CHECK(!bypass_dedup_filter_rx(&fsm, &frame, out, NULL, &batch_dup),
          "filter NULL out_n");

    frame.record_count = 0U;
    CHECK(!bypass_dedup_filter_rx(&fsm, &frame, out, &out_n, &batch_dup),
          "filter rejects count 0");
    CHECK(!bypass_dedup_commit_rx(&fsm, &frame, out, 0U),
          "commit rejects count 0");

    frame.record_count = (uint8_t)(PROTO_AGG_MAX_RECORDS_50K + 1U);
    CHECK(!bypass_dedup_filter_rx(&fsm, &frame, out, &out_n, &batch_dup),
          "filter rejects count > 8");
    CHECK(!bypass_dedup_commit_rx(&fsm, &frame, out, 0U),
          "commit rejects count > 8");

    frame.record_count = 2U;
    CHECK(!bypass_dedup_commit_rx(&fsm, &frame, out, 3U),
          "commit rejects accepted > record_count");
    CHECK(!bypass_dedup_commit_rx(&fsm, &frame, NULL, 1U),
          "commit rejects NULL accepted with count > 0");
    CHECK(!bypass_dedup_commit_rx(NULL, &frame, out, 0U), "commit NULL fsm");
    CHECK(!bypass_dedup_commit_rx(&fsm, NULL, out, 0U), "commit NULL frame");
}

static void test_busy_hold_and_no_bypass_target(void)
{
    bypass_dedup_fsm_t fsm;

    CHECK(bypass_fsm_init(&fsm, TEST_PRIMARY_DST, TEST_BYPASS_DST, true,
                          TEST_STRONG_THR), "init ok");

    /* 连丢 2 次 ACK 后收到 BUSY_HOLD，必须清零失败计数且保持主路。 */
    CHECK(!bypass_fsm_on_tx_timeout(&fsm), "timeout 1");
    CHECK(!bypass_fsm_on_tx_timeout(&fsm), "timeout 2");
    CHECK(fsm.link_fail_count == 2U, "fail count is 2");
    bypass_fsm_on_tx_ack(&fsm, PROTO_FLOW_BUSY_HOLD);
    CHECK(fsm.link_fail_count == 0U, "BUSY_HOLD resets link_fail_count");
    CHECK(bypass_fsm_tx_state(&fsm) == BYPASS_TX_NORMAL, "stays normal");

    /* 非法 flow_ctrl 不应清零失败计数。 */
    CHECK(!bypass_fsm_on_tx_timeout(&fsm), "timeout 1 again");
    CHECK(!bypass_fsm_on_tx_timeout(&fsm), "timeout 2 again");
    bypass_fsm_on_tx_ack(&fsm, (proto_flow_ctrl_t)3U);
    CHECK(fsm.link_fail_count == 2U, "illegal flow_ctrl ignored");

    /* OK 与 WARN_PACE 同样清零失败计数。 */
    bypass_fsm_on_tx_ack(&fsm, PROTO_FLOW_WARN_PACE);
    CHECK(fsm.link_fail_count == 0U, "WARN_PACE resets link_fail_count");
    CHECK(!bypass_fsm_on_tx_timeout(&fsm), "timeout 1 after warn");
    bypass_fsm_on_tx_ack(&fsm, PROTO_FLOW_OK);
    CHECK(fsm.link_fail_count == 0U, "OK resets link_fail_count");

    /* 再连续 3 次超时才进入 S1_50K。 */
    CHECK(!bypass_fsm_on_tx_timeout(&fsm), "post-ack timeout 1");
    CHECK(!bypass_fsm_on_tx_timeout(&fsm), "post-ack timeout 2");
    CHECK(bypass_fsm_tx_state(&fsm) == BYPASS_TX_NORMAL, "still normal at 2");
    CHECK(bypass_fsm_on_tx_timeout(&fsm), "post-ack timeout 3 enters S1");
    CHECK(bypass_fsm_is_bypass_active(&fsm), "bypass active");
    CHECK(!bypass_fsm_use_lrm(&fsm), "S1 does not use LRM");
    CHECK(bypass_fsm_active_dst(&fsm) == TEST_BYPASS_DST, "dst is bypass C");
    CHECK(fsm.bypass_enter_count == 1U, "enter count is 1");

    /* 排班更新去掉旁路目标时安全退回主路。 */
    bypass_fsm_set_targets(&fsm, 0x0012U, 0U, false);
    CHECK(bypass_fsm_tx_state(&fsm) == BYPASS_TX_NORMAL, "back to normal");
    CHECK(bypass_fsm_active_dst(&fsm) == 0x0012U, "dst updated to new B");

    /* 无旁路目标时持续超时不得误切旁路。 */
    CHECK(!bypass_fsm_on_tx_timeout(&fsm), "no-bypass timeout 1");
    CHECK(!bypass_fsm_on_tx_timeout(&fsm), "no-bypass timeout 2");
    CHECK(!bypass_fsm_on_tx_timeout(&fsm), "no-bypass timeout 3");
    CHECK(!bypass_fsm_on_tx_timeout(&fsm), "no-bypass timeout 4");
    CHECK(!bypass_fsm_is_bypass_active(&fsm), "never enters bypass");
    CHECK(bypass_fsm_active_dst(&fsm) == 0x0012U, "keeps primary dst");
}

static void test_s1_degradation_and_timers(void)
{
    bypass_dedup_fsm_t fsm;

    /* 通道 A：S1 50k 一次 LBT 忙立即降级到 W_byp LRM。 */
    CHECK(bypass_fsm_init(&fsm, TEST_PRIMARY_DST, TEST_BYPASS_DST, true,
                          TEST_STRONG_THR), "init A");
    CHECK(!bypass_fsm_on_s1_lbt_busy(&fsm), "lbt busy ignored in normal");
    enter_s1_bypass(&fsm);
    CHECK(bypass_fsm_on_s1_lbt_busy(&fsm), "lbt busy enters LRM");
    CHECK(bypass_fsm_tx_state(&fsm) == BYPASS_TX_WBYP_LRM, "state is LRM");
    CHECK(bypass_fsm_use_lrm(&fsm), "use_lrm true");
    CHECK(!bypass_fsm_on_s1_lbt_busy(&fsm), "lbt busy ignored in LRM");
    CHECK(!bypass_fsm_on_tx_timeout(&fsm), "timeout ignored in LRM");

    /* 持续旁路 60 s 判据与探测间隔 10 s 判据。 */
    bypass_fsm_tick(&fsm, 9U);
    CHECK(!bypass_fsm_probe_due(&fsm), "probe not due at 9 s");
    bypass_fsm_tick(&fsm, 1U);
    CHECK(bypass_fsm_probe_due(&fsm), "probe due at 10 s");
    bypass_fsm_on_link_probe_timeout(&fsm);
    CHECK(!bypass_fsm_probe_due(&fsm), "probe timer reset after timeout");
    bypass_fsm_tick(&fsm, 49U);
    CHECK(!bypass_fsm_sustained_60s(&fsm), "not sustained at 59 s");
    bypass_fsm_tick(&fsm, 1U);
    CHECK(bypass_fsm_sustained_60s(&fsm), "sustained at 60 s");

    /* 通道 B：S1 50k 连续 3 次超时降级，BUSY_HOLD 清零 s1_fail_count。 */
    CHECK(bypass_fsm_init(&fsm, TEST_PRIMARY_DST, TEST_BYPASS_DST, true,
                          TEST_STRONG_THR), "init B");
    enter_s1_bypass(&fsm);
    CHECK(!bypass_fsm_on_tx_timeout(&fsm), "S1 timeout 1");
    CHECK(!bypass_fsm_on_tx_timeout(&fsm), "S1 timeout 2");
    CHECK(fsm.s1_fail_count == 2U, "s1_fail_count is 2");
    bypass_fsm_on_tx_ack(&fsm, PROTO_FLOW_BUSY_HOLD);
    CHECK(fsm.s1_fail_count == 0U, "BUSY_HOLD clears s1_fail_count");
    CHECK(bypass_fsm_tx_state(&fsm) == BYPASS_TX_S1_50K, "stays S1");
    CHECK(!bypass_fsm_on_tx_timeout(&fsm), "S1 retry timeout 1");
    CHECK(!bypass_fsm_on_tx_timeout(&fsm), "S1 retry timeout 2");
    CHECK(bypass_fsm_on_tx_timeout(&fsm), "S1 retry timeout 3 enters LRM");
    CHECK(bypass_fsm_tx_state(&fsm) == BYPASS_TX_WBYP_LRM, "now in LRM");
}

static void test_switchback_four_gates(void)
{
    bypass_dedup_fsm_t fsm;

    CHECK(bypass_fsm_init(&fsm, TEST_PRIMARY_DST, TEST_BYPASS_DST, true,
                          TEST_STRONG_THR), "init ok");
    enter_s1_bypass(&fsm);

    /* 门禁 1：仅有 2 次强探测 ACK（即便 dwell >= 30）也拒绝回切。 */
    bypass_fsm_tick(&fsm, 30U);
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -80, -80, false), "probe 1");
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -80, -80, false), "probe 2");
    CHECK(bypass_fsm_is_bypass_active(&fsm), "2 probes rejected");

    /* 中间 1 次探测超时清零连续计数，必须重新攒满 3 次。 */
    bypass_fsm_on_link_probe_timeout(&fsm);
    CHECK(fsm.probe_consec_ok == 0U, "probe timeout resets consec ok");
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -80, -80, false), "re-probe 1");
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -80, -80, false), "re-probe 2");
    CHECK(bypass_fsm_is_bypass_active(&fsm), "still need 3rd probe");

    /* 门禁 2：单向弱链（前向 -80，反向 -90 < -85）拒绝回切。 */
    bypass_fsm_on_link_probe_timeout(&fsm);
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -80, -90, false), "asym 1");
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -80, -90, false), "asym 2");
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -80, -90, false), "asym 3");
    CHECK(bypass_fsm_is_bypass_active(&fsm), "weak reverse blocks switchback");

    /* 反向强但前向弱同样拒绝回切。 */
    bypass_fsm_on_link_probe_timeout(&fsm);
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -90, -80, false), "fwd weak 1");
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -90, -80, false), "fwd weak 2");
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -90, -80, false), "fwd weak 3");
    CHECK(bypass_fsm_is_bypass_active(&fsm), "weak forward blocks switchback");

    /* 整数求和精确边界：-84 + -86 + -86 = -256 < -255 -> 拒绝。 */
    bypass_fsm_on_link_probe_timeout(&fsm);
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -84, -84, false), "sum bnd 1");
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -86, -86, false), "sum bnd 2");
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -86, -86, false), "sum bnd 3");
    CHECK(bypass_fsm_is_bypass_active(&fsm), "-256 < -255 rejected");

    /* 滑动窗口第 4 次补 -83：-86 + -86 + -83 = -255 == 3*(-85) -> 允许。 */
    CHECK(bypass_fsm_on_link_probe_reply(&fsm, -83, -83, false),
          "exact mean -85 allowed");
    CHECK(bypass_fsm_tx_state(&fsm) == BYPASS_TX_NORMAL, "back to normal");
    CHECK(fsm.switchback_count == 1U, "switchback count is 1");
    CHECK(fsm.switchback_cooldown_sec == BYPASS_SWITCHBACK_COOLDOWN_SEC,
          "cooldown set to 60 s");

    /* 门禁 4：回切后立刻再次进入旁路，冷却未归零时拒绝二次回切。 */
    enter_s1_bypass(&fsm);
    bypass_fsm_tick(&fsm, 30U);
    CHECK(fsm.switchback_cooldown_sec == 30U, "cooldown decremented to 30 s");
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -80, -80, false), "cd p1");
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -80, -80, false), "cd p2");
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -80, -80, false), "cd p3");
    CHECK(bypass_fsm_is_bypass_active(&fsm), "cooldown blocks switchback");

    /* 冷却归零后执行 try_switchback(false) 成功。 */
    bypass_fsm_tick(&fsm, 30U);
    CHECK(fsm.switchback_cooldown_sec == 0U, "cooldown reached 0");
    CHECK(bypass_fsm_try_switchback(&fsm, false), "switchback after cooldown");
    CHECK(fsm.switchback_count == 2U, "switchback count is 2");

    /* 门禁 3：驻留时长 29 s < 30 s 拒绝回切，补 1 s 后允许。 */
    bypass_fsm_tick(&fsm, 60U);
    enter_s1_bypass(&fsm);
    bypass_fsm_tick(&fsm, 29U);
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -80, -80, false), "dw p1");
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -80, -80, false), "dw p2");
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -80, -80, false), "dw p3");
    CHECK(bypass_fsm_is_bypass_active(&fsm), "dwell 29 s rejected");
    bypass_fsm_tick(&fsm, 1U);

    /* 在途挂起：条件满足但 has_inflight=true 时置 pending 暂不回切。 */
    CHECK(!bypass_fsm_try_switchback(&fsm, true), "inflight defers switchback");
    CHECK(fsm.switchback_pending, "switchback_pending set");
    CHECK(bypass_fsm_is_bypass_active(&fsm), "still bypass while inflight");

    /* 挂起期间若收到弱探测导致均值不达标（-80-80-96=-256<-255），必须撤销 pending。 */
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -96, -96, false),
          "weak probe revokes pending");
    CHECK(!fsm.switchback_pending, "pending cleared");
    CHECK(bypass_fsm_is_bypass_active(&fsm), "stays bypass");

    /* 挂起期间若发生探测超时，必须撤销 switchback_pending。 */
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -80, -80, true), "to p1");
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -80, -80, true), "to p2");
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -80, -80, true), "to p3");
    CHECK(fsm.switchback_pending, "pending set before timeout");
    bypass_fsm_on_link_probe_timeout(&fsm);
    CHECK(!fsm.switchback_pending, "probe timeout revokes pending");
    CHECK(fsm.probe_consec_ok == 0U, "probe timeout resets consec ok 2");

    /* 再补 3 次强探测，先挂起后排空执行回切。 */
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -80, -80, true), "p4 inflight");
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -80, -80, true), "p5 inflight");
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -80, -80, true), "p6 inflight");
    CHECK(fsm.switchback_pending, "pending set again");
    CHECK(bypass_fsm_try_switchback(&fsm, false), "drained executes switchback");
    CHECK(!fsm.switchback_pending, "pending cleared after switchback");
    CHECK(fsm.switchback_count == 3U, "switchback count is 3");
}

static void test_set_targets_transitions(void)
{
    bypass_dedup_fsm_t fsm;
    proto_agg_data_t frame;
    proto_record_t out[PROTO_AGG_MAX_RECORDS_50K];
    uint8_t out_n = 0U;
    bool batch_dup = false;

    /* 1. 持续 60 s 旁路 -> 提升原 C 为新主路、D 为新旁路，去重历史全保留。 */
    CHECK(bypass_fsm_init(&fsm, TEST_PRIMARY_DST, TEST_BYPASS_DST, true,
                          TEST_STRONG_THR), "init targets 1");
    frame = make_agg(0x10U, TEST_PRIMARY_DST, 7U, 1U);
    frame.records[0] = make_rec(1U, 1U, 55U);
    CHECK(bypass_dedup_filter_rx(&fsm, &frame, out, &out_n, NULL),
          "filter with NULL out_batch_dup");
    CHECK(out_n == 1U, "NULL out_batch_dup keeps new record");
    CHECK(bypass_dedup_commit_rx(&fsm, &frame, out, out_n),
          "commit before target switch");
    CHECK(bypass_dedup_filter_rx(&fsm, &frame, out, &out_n, NULL),
          "L1 dup with NULL out_batch_dup");
    CHECK(out_n == 0U, "NULL out_batch_dup drops L1 dup");

    enter_s1_bypass(&fsm);
    bypass_fsm_tick(&fsm, 60U);
    fsm.switchback_cooldown_sec = 40U;
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -80, -80, false), "t1 p1");
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -80, -80, false), "t1 p2");
    CHECK(bypass_fsm_sustained_60s(&fsm), "sustained 60 s before promote");

    bypass_fsm_set_targets(&fsm, TEST_BYPASS_DST, 0x0004U, true);
    CHECK(bypass_fsm_tx_state(&fsm) == BYPASS_TX_NORMAL, "promoted to normal");
    CHECK(bypass_fsm_active_dst(&fsm) == TEST_BYPASS_DST, "active dst is C");
    CHECK(!bypass_fsm_sustained_60s(&fsm), "sustained cleared on promote");
    CHECK(fsm.bypass_dwell_sec == 0U, "dwell cleared on promote");
    CHECK(fsm.probe_consec_ok == 0U, "probe consec cleared on promote");
    CHECK(fsm.probe_timer_sec == 0U, "probe timer cleared on promote");
    CHECK(fsm.switchback_cooldown_sec == 0U, "cooldown cleared on new primary");
    CHECK(fsm.link_fail_count == 0U, "link_fail_count cleared");
    CHECK(fsm.s1_fail_count == 0U, "s1_fail_count cleared");
    CHECK(!fsm.switchback_pending, "switchback_pending cleared");

    /* 断言原有 src_table（Layer 1）与 dedup_ring（Layer 2）100% 保留。 */
    CHECK(bypass_dedup_filter_rx(&fsm, &frame, out, &out_n, &batch_dup),
          "L1 check after promote");
    CHECK(out_n == 0U && batch_dup, "src_table preserved after promote");
    frame.hop_src = 0x22U;
    frame.batch_seq = 8U;
    CHECK(bypass_dedup_filter_rx(&fsm, &frame, out, &out_n, &batch_dup),
          "L2 check after promote");
    CHECK(out_n == 0U && !batch_dup, "dedup_ring preserved after promote");

    /* 2. 主路态累计 2 次失败后更换 primary_dst，须重新满 3 次超时才旁路。 */
    CHECK(!bypass_fsm_on_tx_timeout(&fsm), "old primary fail 1");
    CHECK(!bypass_fsm_on_tx_timeout(&fsm), "old primary fail 2");
    CHECK(fsm.link_fail_count == 2U, "fail count is 2 before switch");
    bypass_fsm_set_targets(&fsm, 0x0005U, 0x0004U, true);
    CHECK(fsm.link_fail_count == 0U, "fail count reset on primary change");
    CHECK(bypass_fsm_active_dst(&fsm) == 0x0005U, "active dst is new primary");
    CHECK(!bypass_fsm_on_tx_timeout(&fsm), "new primary fail 1");
    CHECK(!bypass_fsm_on_tx_timeout(&fsm), "new primary fail 2");
    CHECK(bypass_fsm_tx_state(&fsm) == BYPASS_TX_NORMAL, "still normal at 2");
    CHECK(bypass_fsm_on_tx_timeout(&fsm), "new primary fail 3 enters S1");

    /* 3. 主路不变、旁路态（WBYP_LRM）更换 bypass_dst 为新 C2。 */
    CHECK(bypass_fsm_on_s1_lbt_busy(&fsm), "enter WBYP_LRM");
    bypass_fsm_tick(&fsm, 20U);
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -80, -80, false), "c2 p1");
    CHECK(!bypass_fsm_on_link_probe_reply(&fsm, -80, -80, false), "c2 p2");
    fsm.s1_fail_count = 2U;
    bypass_fsm_set_targets(&fsm, 0x0005U, 0x0006U, true);
    CHECK(bypass_fsm_tx_state(&fsm) == BYPASS_TX_S1_50K, "reset to S1_50K");
    CHECK(fsm.s1_fail_count == 0U, "s1_fail_count cleared for C2");
    CHECK(bypass_fsm_active_dst(&fsm) == 0x0006U, "active dst is C2");
    CHECK(fsm.bypass_dwell_sec == 20U, "dwell preserved for same primary");
    CHECK(fsm.probe_consec_ok == 2U, "probe progress preserved");

    /* 4. 参数无变化时调用 set_targets 完全幂等、零副作用。 */
    CHECK(bypass_fsm_on_s1_lbt_busy(&fsm), "re-enter WBYP_LRM");
    bypass_fsm_tick(&fsm, 5U);
    bypass_fsm_set_targets(&fsm, 0x0005U, 0x0006U, true);
    CHECK(bypass_fsm_tx_state(&fsm) == BYPASS_TX_WBYP_LRM, "idempotent LRM");
    CHECK(fsm.bypass_dwell_sec == 25U, "idempotent dwell");
    CHECK(fsm.probe_consec_ok == 2U, "idempotent probe_consec_ok");

    CHECK(bypass_fsm_init(&fsm, TEST_PRIMARY_DST, TEST_BYPASS_DST, true,
                          TEST_STRONG_THR), "re-init for normal idempotent");
    CHECK(!bypass_fsm_on_tx_timeout(&fsm), "norm fail 1");
    CHECK(!bypass_fsm_on_tx_timeout(&fsm), "norm fail 2");
    bypass_fsm_set_targets(&fsm, TEST_PRIMARY_DST, TEST_BYPASS_DST, true);
    CHECK(bypass_fsm_tx_state(&fsm) == BYPASS_TX_NORMAL, "idempotent normal");
    CHECK(fsm.link_fail_count == 2U, "idempotent link_fail_count");

    /* 5. 主路不变、仅将 has_bypass_target 置 false 时退回主路并保留冷却。 */
    CHECK(bypass_fsm_init(&fsm, TEST_PRIMARY_DST, TEST_BYPASS_DST, true,
                          TEST_STRONG_THR), "re-init for drop bypass");
    enter_s1_bypass(&fsm);
    fsm.switchback_cooldown_sec = 33U;
    bypass_fsm_set_targets(&fsm, TEST_PRIMARY_DST, TEST_BYPASS_DST, false);
    CHECK(bypass_fsm_tx_state(&fsm) == BYPASS_TX_NORMAL, "drop bypass normal");
    CHECK(fsm.switchback_cooldown_sec == 33U, "cooldown kept on same primary");
    CHECK(fsm.link_fail_count == 0U, "fail count cleared on drop bypass");
}

static void test_dedup_two_phase_and_ring(void)
{
    bypass_dedup_fsm_t fsm;
    proto_agg_data_t frame;
    proto_record_t out[PROTO_AGG_MAX_RECORDS_50K];
    uint8_t out_n = 0U;
    bool batch_dup = false;
    uint16_t seq;
    uint8_t idx;

    CHECK(bypass_fsm_init(&fsm, TEST_PRIMARY_DST, TEST_BYPASS_DST, true,
                          TEST_STRONG_THR), "init ok");

    /* 两阶段红区 BUSY_HOLD 不污染：filter 后不 commit，再次 filter 仍保留。 */
    frame = make_agg(0x10U, 0x02U, 5U, 2U);
    frame.records[0] = make_rec(1U, 1U, 100U);
    frame.records[1] = make_rec(1U, 2U, 100U);
    CHECK(bypass_dedup_filter_rx(&fsm, &frame, out, &out_n, &batch_dup),
          "filter 1 ok");
    CHECK(out_n == 2U && !batch_dup, "2 new records before commit");

    /* 模拟红区 BUSY_HOLD 拒收（不调 commit_rx），重传必须依然输出 2 条。 */
    CHECK(bypass_dedup_filter_rx(&fsm, &frame, out, &out_n, &batch_dup),
          "filter retry after busy hold");
    CHECK(out_n == 2U && !batch_dup, "not polluted by rejected batch");

    /* 接收并 commit 后，相同 hop_src + batch_seq 命中 Layer 1。 */
    CHECK(bypass_dedup_commit_rx(&fsm, &frame, out, out_n), "commit ok");
    CHECK(bypass_dedup_filter_rx(&fsm, &frame, out, &out_n, &batch_dup),
          "filter after commit");
    CHECK(out_n == 0U && batch_dup, "Layer 1 dup hit");
    CHECK(bypass_dedup_commit_rx(&fsm, &frame, out, 0U), "commit L1 dup stat");
    CHECK(fsm.l1_dup_count == 1U, "l1_dup_count incremented");

    /* 跨跳去重：不同 hop_src/batch_seq 携带 {R2, R3} -> 仅留 {R3}。 */
    frame = make_agg(0x20U, 0x03U, 1U, 2U);
    frame.records[0] = make_rec(1U, 2U, 100U);
    frame.records[1] = make_rec(1U, 3U, 4095U);
    CHECK(bypass_dedup_filter_rx(&fsm, &frame, out, &out_n, &batch_dup),
          "cross-hop filter");
    CHECK(out_n == 1U && !batch_dup, "R2 filtered, R3 kept");
    CHECK(out[0].sensor_id == 3U && out[0].seq12 == 4095U, "kept R3");
    CHECK(bypass_dedup_commit_rx(&fsm, &frame, out, out_n), "commit R3");
    CHECK(fsm.l2_dup_count == 1U, "l2_dup_count is 1");

    /* seq12 跨越 4095 -> 0 须准确区分不误杀；同时验证批内自去重。 */
    frame = make_agg(0x20U, 0x03U, 2U, 3U);
    frame.records[0] = make_rec(1U, 3U, 0U);
    frame.records[1] = make_rec(1U, 3U, 0U);
    frame.records[2] = make_rec(1U, 3U, 4095U);
    CHECK(bypass_dedup_filter_rx(&fsm, &frame, out, &out_n, &batch_dup),
          "wrap & intra-dup filter");
    CHECK(out_n == 1U && !batch_dup, "only single seq12=0 survives");
    CHECK(out[0].seq12 == 0U, "seq12=0 kept");
    CHECK(bypass_dedup_commit_rx(&fsm, &frame, out, out_n), "commit seq12=0");
    CHECK(fsm.l2_dup_count == 3U, "l2_dup_count adds 2");

    /* 32 条滑窗满载滚动：压入 32 条后第 1 条仍在，第 33 条顶出第 1 条。 */
    CHECK(bypass_fsm_init(&fsm, TEST_PRIMARY_DST, TEST_BYPASS_DST, true,
                          TEST_STRONG_THR), "re-init for ring test");
    for (seq = 0U; seq < BYPASS_DEDUP_RING_SIZE; seq++)
    {
        frame = make_agg(0x30U, 0x02U, (uint8_t)seq, 1U);
        frame.records[0] = make_rec(2U, 1U, seq);
        CHECK(bypass_dedup_filter_rx(&fsm, &frame, out, &out_n, &batch_dup),
              "ring fill filter");
        CHECK(out_n == 1U, "ring fill record is new");
        CHECK(bypass_dedup_commit_rx(&fsm, &frame, out, out_n),
              "ring fill commit");
    }

    frame = make_agg(0x31U, 0x02U, 0U, 1U);
    frame.records[0] = make_rec(2U, 1U, 0U);
    CHECK(bypass_dedup_filter_rx(&fsm, &frame, out, &out_n, &batch_dup),
          "check entry 0 still in ring");
    CHECK(out_n == 0U && !batch_dup, "entry 0 deduped by Layer 2");

    /* 压入第 33 条（seq=32）顶出第 1 条（seq=0）。 */
    frame = make_agg(0x30U, 0x02U, 32U, 1U);
    frame.records[0] = make_rec(2U, 1U, 32U);
    CHECK(bypass_dedup_filter_rx(&fsm, &frame, out, &out_n, &batch_dup),
          "entry 32 filter");
    CHECK(out_n == 1U, "entry 32 is new");
    CHECK(bypass_dedup_commit_rx(&fsm, &frame, out, out_n), "entry 32 commit");

    frame = make_agg(0x31U, 0x02U, 1U, 1U);
    frame.records[0] = make_rec(2U, 1U, 0U);
    CHECK(bypass_dedup_filter_rx(&fsm, &frame, out, &out_n, &batch_dup),
          "entry 0 after eviction");
    CHECK(out_n == 1U && !batch_dup, "entry 0 evicted and accepted again");

    /* 上游跟踪表超过 8 个不同 hop_src 轮转安全不越界。 */
    for (idx = 0U; idx < 12U; idx++)
    {
        frame = make_agg((uint16_t)(0x100U + idx), 0x02U, idx, 1U);
        frame.records[0] = make_rec(3U, idx, idx);
        CHECK(bypass_dedup_filter_rx(&fsm, &frame, out, &out_n, &batch_dup),
              "src wrap filter");
        CHECK(bypass_dedup_commit_rx(&fsm, &frame, out, out_n),
              "src wrap commit");
    }
    CHECK(fsm.src_rr_idx < BYPASS_MAX_SRC_TRACK, "src_rr_idx bounded");

    /* 最新插入的第 12 个源仍可命中 Layer 1。 */
    frame = make_agg(0x10BU, 0x02U, 11U, 1U);
    frame.records[0] = make_rec(3U, 11U, 11U);
    CHECK(bypass_dedup_filter_rx(&fsm, &frame, out, &out_n, &batch_dup),
          "latest src L1 check");
    CHECK(out_n == 0U && batch_dup, "latest src hits L1");
}

static void test_tick_saturation(void)
{
    bypass_dedup_fsm_t fsm;

    CHECK(bypass_fsm_init(&fsm, TEST_PRIMARY_DST, TEST_BYPASS_DST, true,
                          TEST_STRONG_THR), "init ok");
    enter_s1_bypass(&fsm);
    fsm.switchback_cooldown_sec = 45U;

    bypass_fsm_tick(&fsm, UINT32_MAX);
    CHECK(fsm.bypass_dwell_sec == UINT16_MAX, "dwell saturated");
    CHECK(fsm.probe_timer_sec == UINT16_MAX, "probe_timer saturated");
    CHECK(fsm.switchback_cooldown_sec == 0U, "cooldown clamped to 0");
    CHECK(bypass_fsm_sustained_60s(&fsm), "sustained true after max tick");
    CHECK(bypass_fsm_probe_due(&fsm), "probe_due true after max tick");

    /* 再次大步长 tick 不应回绕。 */
    bypass_fsm_tick(&fsm, 100U);
    CHECK(fsm.bypass_dwell_sec == UINT16_MAX, "dwell stays saturated");
    CHECK(fsm.probe_timer_sec == UINT16_MAX, "probe_timer stays saturated");
}

int main(void)
{
    test_sizes_and_defensive_api();
    test_busy_hold_and_no_bypass_target();
    test_s1_degradation_and_timers();
    test_switchback_four_gates();
    test_set_targets_transitions();
    test_dedup_two_phase_and_ring();
    test_tick_saturation();

    if (g_failures != 0)
    {
        (void)fprintf(stderr, "bypass_dedup_fsm_test: FAIL (%d failures)\n",
                      g_failures);
        return 1;
    }

    (void)printf("bypass_dedup_fsm_test: PASS\n");
    return 0;
}
