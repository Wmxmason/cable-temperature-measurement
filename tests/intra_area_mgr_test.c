#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "intra_area_mgr.h"

#define TEST_AREA_ID       0x0102U
#define TEST_OTHER_AREA_ID 0x0103U

static int g_failures = 0;

static void check_true(bool cond, const char *expr, int line)
{
    if (!cond)
    {
        fprintf(stderr, "FAIL line %d: %s\n", line, expr);
        g_failures++;
    }
}

#define CHECK(expr) check_true((expr), #expr, __LINE__)

static proto_s_data_t make_s_data(uint8_t slot_id,
                                  bool is_l2_retry,
                                  uint16_t area_id,
                                  uint16_t sensor_id,
                                  int16_t temp_centi_c,
                                  uint16_t hum_centi_pct,
                                  uint16_t seq12,
                                  uint8_t age4)
{
    proto_s_data_t frame;

    memset(&frame, 0, sizeof(frame));
    frame.slot_id = slot_id;
    frame.is_l2_retry = is_l2_retry;
    frame.record.area_id = area_id;
    frame.record.sensor_id = sensor_id;
    frame.record.temp_centi_c = temp_centi_c;
    frame.record.hum_centi_pct = hum_centi_pct;
    frame.record.seq12 = seq12;
    frame.record.age4 = age4;
    return frame;
}

static bool join_sensor(intra_area_mgr_t *mgr,
                        uint16_t sensor_id,
                        bool is_rejoin,
                        int16_t phase_err_ticks,
                        proto_join_rsp_t *rsp)
{
    proto_join_req_t req;

    req.is_rejoin = is_rejoin;
    req.target_area_id = mgr->area_id;
    req.sensor_id = sensor_id;
    return intra_area_mgr_on_join_req(mgr, &req, phase_err_ticks, rsp);
}

static void assert_l2_offset_is_free(const intra_area_mgr_t *mgr,
                                     uint16_t sf_idx_epoch,
                                     uint8_t offset)
{
    uint32_t cand_sf;
    uint8_t slot_id;

    CHECK((offset >= 1U) && (offset <= PROTO_SUPERFRAMES_PER_CYCLE));
    cand_sf = ((uint32_t)sf_idx_epoch + (uint32_t)offset) %
              PROTO_SUPERFRAMES_PER_CYCLE;

    for (slot_id = 0U; slot_id < PROTO_MAX_SENSORS_PER_AREA; slot_id++)
    {
        if (!mgr->slots[slot_id].occupied)
        {
            continue;
        }

        CHECK(cand_sf != (uint32_t)proto_local_l2_retry_sf(mgr->area_id,
                                                           slot_id,
                                                           1U));
        CHECK(cand_sf != (uint32_t)proto_local_l2_retry_sf(mgr->area_id,
                                                           slot_id,
                                                           2U));
    }
}

static void test_budget_and_null_guards(void)
{
    intra_area_mgr_t mgr;
    proto_area_bcn_t bcn;
    proto_join_req_t req;
    proto_join_rsp_t rsp;
    proto_s_data_t data;
    proto_s_ack_t ack;
    proto_record_t recs[2];
    intra_area_snap_t snaps[2];
    uint8_t raw[PROTO_S_DATA_LEN];

    printf("sizeof(intra_area_slot_t) = %lu, sizeof(intra_area_mgr_t) = %lu\n",
           (unsigned long)sizeof(intra_area_slot_t),
           (unsigned long)sizeof(intra_area_mgr_t));
    CHECK(sizeof(intra_area_mgr_t) <= INTRA_AREA_SRAM_BUDGET_BYTES);

    memset(&req, 0, sizeof(req));
    memset(&rsp, 0, sizeof(rsp));
    memset(&data, 0, sizeof(data));
    memset(&ack, 0, sizeof(ack));
    memset(raw, 0, sizeof(raw));

    CHECK(!intra_area_mgr_init(NULL, TEST_AREA_ID));
    CHECK(intra_area_mgr_occupied_mask(NULL) == 0U);
    CHECK(intra_area_mgr_active_count(NULL) == 0U);
    CHECK(intra_area_mgr_pending_count(NULL) == 0U);
    CHECK(intra_area_mgr_max_wait_age_sec(NULL) == 0U);
    CHECK(intra_area_mgr_find_slot(NULL, 1U) == INTRA_AREA_INVALID_SLOT);
    CHECK(!intra_area_mgr_evict_slot(NULL, 0U));
    CHECK(intra_area_mgr_next_free_l2_offset(NULL, 0U) == 1U);
    CHECK(!intra_area_mgr_build_bcn(NULL, 0U, 0U, 0U, true, &bcn));
    CHECK(!intra_area_mgr_on_join_req(NULL, &req, 0, &rsp));
    CHECK(!intra_area_mgr_on_s_data(NULL, &data, 0, &ack));
    CHECK(!intra_area_mgr_on_s_data_raw(NULL, raw, sizeof(raw), 0, &ack));
    CHECK(intra_area_mgr_pick_pending(NULL, 2U, 0U, recs, snaps) == 0U);
    CHECK(!intra_area_mgr_retire_snapshot(NULL, &snaps[0]));
    CHECK(intra_area_mgr_retire_batch(NULL, snaps, 1U) == 0U);
    CHECK(intra_area_mgr_tick(NULL, 1U) == 0U);

    CHECK(intra_area_mgr_init(&mgr, TEST_AREA_ID));
    CHECK(mgr.area_id == TEST_AREA_ID);
    CHECK(mgr.local_ch == proto_local_channel(TEST_AREA_ID));
    CHECK(intra_area_mgr_occupied_mask(&mgr) == 0U);
    CHECK(intra_area_mgr_active_count(&mgr) == 0U);
    CHECK(intra_area_mgr_pending_count(&mgr) == 0U);
    CHECK(intra_area_mgr_max_wait_age_sec(&mgr) == 0U);

    CHECK(!intra_area_mgr_evict_slot(&mgr, PROTO_MAX_SENSORS_PER_AREA));
    CHECK(!intra_area_mgr_evict_slot(&mgr, 0U));
    CHECK(!intra_area_mgr_build_bcn(&mgr, 0U, 0U, 0U, true, NULL));
    CHECK(!intra_area_mgr_on_join_req(&mgr, NULL, 0, &rsp));
    CHECK(!intra_area_mgr_on_join_req(&mgr, &req, 0, NULL));
    CHECK(!intra_area_mgr_on_s_data(&mgr, NULL, 0, &ack));
    CHECK(!intra_area_mgr_on_s_data(&mgr, &data, 0, NULL));
    CHECK(!intra_area_mgr_on_s_data_raw(&mgr, NULL, sizeof(raw), 0, &ack));
    CHECK(!intra_area_mgr_on_s_data_raw(&mgr, raw, sizeof(raw), 0, NULL));
    CHECK(intra_area_mgr_pick_pending(&mgr, 0U, 0U, recs, snaps) == 0U);
    CHECK(intra_area_mgr_pick_pending(&mgr, 2U, 0U, NULL, snaps) == 0U);
    CHECK(intra_area_mgr_pick_pending(&mgr, 2U, 0U, recs, NULL) == 0U);
    CHECK(!intra_area_mgr_retire_snapshot(&mgr, NULL));
    snaps[0].slot_id = PROTO_MAX_SENSORS_PER_AREA;
    snaps[0].snap_ver = 0U;
    CHECK(!intra_area_mgr_retire_snapshot(&mgr, &snaps[0]));
    CHECK(intra_area_mgr_retire_batch(&mgr, NULL, 1U) == 0U);
    CHECK(intra_area_mgr_retire_batch(&mgr, snaps, 0U) == 0U);

    data = make_s_data(9U, false, TEST_AREA_ID, 1U, 2500, 5000U, 0U, 0U);
    CHECK(!intra_area_mgr_on_s_data(&mgr, &data, 0, &ack));
    data = make_s_data(0U, false, TEST_AREA_ID, 1U, 2500, 5000U, 4096U, 0U);
    CHECK(!intra_area_mgr_on_s_data(&mgr, &data, 0, &ack));
    data = make_s_data(0U, false, TEST_AREA_ID, 1U, 2500, 5000U, 0U, 16U);
    CHECK(!intra_area_mgr_on_s_data(&mgr, &data, 0, &ack));
}

static void test_join_capacity_and_idempotent_rejoin(void)
{
    intra_area_mgr_t mgr;
    proto_join_req_t foreign_req;
    proto_join_rsp_t rsp;
    proto_area_bcn_t bcn;
    proto_s_data_t data;
    proto_s_ack_t ack;
    uint8_t i;

    CHECK(intra_area_mgr_init(&mgr, TEST_AREA_ID));

    foreign_req.is_rejoin = false;
    foreign_req.target_area_id = TEST_OTHER_AREA_ID;
    foreign_req.sensor_id = 0x2001U;
    CHECK(!intra_area_mgr_on_join_req(&mgr, &foreign_req, -12, &rsp));
    CHECK(intra_area_mgr_active_count(&mgr) == 0U);

    for (i = 0U; i < PROTO_MAX_SENSORS_PER_AREA; i++)
    {
        uint16_t sid = (uint16_t)(0x1000U + i);

        CHECK(join_sensor(&mgr, sid, false, (int16_t)(i - 4), &rsp));
        CHECK(rsp.accepted);
        CHECK(rsp.slot_id == i);
        CHECK(rsp.area_id == TEST_AREA_ID);
        CHECK(rsp.sensor_id == sid);
        CHECK(rsp.sf_nom == proto_local_sf_nom(TEST_AREA_ID, i));
        CHECK(rsp.local_ch == proto_local_channel(TEST_AREA_ID));
        CHECK(rsp.phase_err_ticks == (int16_t)(i - 4));
        CHECK(intra_area_mgr_find_slot(&mgr, sid) == i);
    }

    CHECK(intra_area_mgr_active_count(&mgr) == 9U);
    CHECK(intra_area_mgr_occupied_mask(&mgr) == PROTO_OCCUPIED_MASK_ALL);
    CHECK(intra_area_mgr_build_bcn(&mgr, 5U, 7U, 0x1234U, true, &bcn));
    CHECK(!bcn.join_permit);
    CHECK(bcn.occupied_mask == PROTO_OCCUPIED_MASK_ALL);

    /* 第 10 个传感器满额拒绝。 */
    CHECK(join_sensor(&mgr, 0x1099U, false, 77, &rsp));
    CHECK(!rsp.accepted);
    CHECK(rsp.slot_id == 0U);
    CHECK(rsp.sf_nom == 0U);
    CHECK(rsp.area_id == TEST_AREA_ID);
    CHECK(rsp.sensor_id == 0x1099U);
    CHECK(rsp.local_ch == proto_local_channel(TEST_AREA_ID));
    CHECK(rsp.phase_err_ticks == 77);
    CHECK(intra_area_mgr_active_count(&mgr) == 9U);
    CHECK(intra_area_mgr_find_slot(&mgr, 0x1099U) == INTRA_AREA_INVALID_SLOT);

    /* 先在槽位 3 上报一条未发出的样本，再模拟同传感器重启幂等重入网。 */
    data = make_s_data(3U, false, TEST_AREA_ID, 0x1003U, 2650, 5100U, 0U, 0U);
    CHECK(intra_area_mgr_on_s_data(&mgr, &data, 10, &ack));
    CHECK(!ack.rejoin_req);
    CHECK(intra_area_mgr_pending_count(&mgr) == 1U);

    CHECK(join_sensor(&mgr, 0x1003U, true, -33, &rsp));
    CHECK(rsp.accepted);
    CHECK(rsp.slot_id == 3U);
    CHECK(rsp.sf_nom == proto_local_sf_nom(TEST_AREA_ID, 3U));
    CHECK(rsp.phase_err_ticks == -33);
    CHECK(intra_area_mgr_active_count(&mgr) == 9U);
    /* 未发出的样本仍保留。 */
    CHECK(intra_area_mgr_pending_count(&mgr) == 1U);
    CHECK(mgr.slots[3].record.temp_centi_c == 2650);

    /* 重入网后允许重启传感器再次从 seq12=0 上报并覆盖写入。 */
    data = make_s_data(3U, false, TEST_AREA_ID, 0x1003U, 2750, 5200U, 0U, 0U);
    CHECK(intra_area_mgr_on_s_data(&mgr, &data, 5, &ack));
    CHECK(!ack.rejoin_req);
    CHECK(mgr.slots[3].pending);
    CHECK(mgr.slots[3].record.temp_centi_c == 2750);
}

static void test_build_bcn_and_free_l2_offset(void)
{
    intra_area_mgr_t mgr;
    proto_area_bcn_t bcn;
    proto_join_rsp_t rsp;
    uint16_t sf;
    uint8_t i;

    CHECK(intra_area_mgr_init(&mgr, TEST_AREA_ID));

    /* sync_valid=false 强制静默信标；sched_ver > 63 拒绝。 */
    CHECK(!intra_area_mgr_build_bcn(&mgr, 0U, 0U, 100U, false, &bcn));
    CHECK(!intra_area_mgr_build_bcn(&mgr,
                                    0U,
                                    (uint8_t)(PROTO_SCHED_VER_MAX + 1U),
                                    100U,
                                    true,
                                    &bcn));

    /* 空表返回 1。 */
    CHECK(intra_area_mgr_next_free_l2_offset(&mgr, 0U) == 1U);
    CHECK(intra_area_mgr_next_free_l2_offset(&mgr, 17U) == 1U);
    CHECK(intra_area_mgr_build_bcn(&mgr, 12U, 63U, 0xABCDU, true, &bcn));
    CHECK(bcn.join_permit);
    CHECK(bcn.area_id == TEST_AREA_ID);
    CHECK(bcn.sf_idx_epoch == 12U);
    CHECK(bcn.occupied_mask == 0U);
    CHECK(bcn.sched_ver == 63U);
    CHECK(bcn.free_l2_offset == 1U);
    CHECK(bcn.rtc_stamp == 0xABCDU);

    /* 部分占用：覆盖全部 30 个起始超帧相位。 */
    CHECK(join_sensor(&mgr, 0x3000U, false, 0, &rsp));
    CHECK(join_sensor(&mgr, 0x3001U, false, 0, &rsp));
    for (sf = 0U; sf < PROTO_SUPERFRAMES_PER_CYCLE; sf++)
    {
        uint8_t off = intra_area_mgr_next_free_l2_offset(&mgr, sf);

        assert_l2_offset_is_free(&mgr, sf, off);
    }

    /* 9 槽全满：仍存在 12 个空闲超帧，逐一验证无碰撞。 */
    for (i = 2U; i < PROTO_MAX_SENSORS_PER_AREA; i++)
    {
        CHECK(join_sensor(&mgr, (uint16_t)(0x3000U + i), false, 0, &rsp));
    }

    for (sf = 0U; sf < PROTO_SUPERFRAMES_PER_CYCLE; sf++)
    {
        uint8_t off = intra_area_mgr_next_free_l2_offset(&mgr, sf);

        assert_l2_offset_is_free(&mgr, sf, off);
    }
    assert_l2_offset_is_free(&mgr,
                             0xFFFFU,
                             intra_area_mgr_next_free_l2_offset(&mgr, 0xFFFFU));
}

static void test_s_data_raw_crc_and_rejoin(void)
{
    intra_area_mgr_t mgr;
    proto_join_rsp_t rsp;
    proto_s_data_t data;
    proto_s_ack_t ack;
    proto_s_ack_t ack_decoded;
    uint8_t raw[PROTO_S_DATA_LEN];
    uint8_t ack_wire[PROTO_S_ACK_LEN];

    CHECK(intra_area_mgr_init(&mgr, TEST_AREA_ID));
    CHECK(join_sensor(&mgr, 0x4001U, false, 0, &rsp));
    CHECK(rsp.slot_id == 0U);

    data = make_s_data(0U, false, TEST_AREA_ID, 0x4001U, -525, 6789U, 0x02ABU, 2U);
    CHECK(proto_encode_s_data(&data, raw, sizeof(raw)) == PROTO_S_DATA_LEN);

    /* 篡改 IntraCRC-16：拒收且不污染槽位。 */
    raw[PROTO_S_DATA_LEN - 1U] ^= 0x55U;
    CHECK(!intra_area_mgr_on_s_data_raw(&mgr, raw, sizeof(raw), 100, &ack));
    CHECK(intra_area_mgr_pending_count(&mgr) == 0U);
    raw[PROTO_S_DATA_LEN - 1U] ^= 0x55U;

    /* 合法 13 B S_DATA 剥离 2 B IntraCRC-16 后存 10 B 记录并回可解码 S_ACK。 */
    CHECK(intra_area_mgr_on_s_data_raw(&mgr, raw, sizeof(raw), -210, &ack));
    CHECK(!ack.rejoin_req);
    CHECK(ack.slot_id == 0U);
    CHECK(ack.echo_seq_low == 0xABU);
    CHECK(ack.assigned_subslot == proto_local_sf_nom(TEST_AREA_ID, 0U));
    CHECK(ack.phase_err_ticks == -210);
    CHECK(proto_encode_s_ack(&ack, ack_wire, sizeof(ack_wire)) ==
          PROTO_S_ACK_LEN);
    CHECK(proto_decode_s_ack(ack_wire, sizeof(ack_wire), &ack_decoded));
    CHECK(!ack_decoded.rejoin_req);
    CHECK(ack_decoded.echo_seq_low == 0xABU);
    CHECK(ack_decoded.phase_err_ticks == -210);

    CHECK(intra_area_mgr_pending_count(&mgr) == 1U);
    CHECK(mgr.slots[0].record.temp_centi_c == -525);
    CHECK(mgr.slots[0].record.hum_centi_pct == 6789U);
    CHECK(mgr.slots[0].record.seq12 == 0x02ABU);
    CHECK(mgr.slots[0].record.age4 == 2U);

    /* 他区 area_id 忽略。 */
    data = make_s_data(0U,
                       false,
                       TEST_OTHER_AREA_ID,
                       0x4001U,
                       9999,
                       1000U,
                       0x0123U,
                       0U);
    CHECK(!intra_area_mgr_on_s_data(&mgr, &data, 0, &ack));
    CHECK(mgr.slots[0].record.temp_centi_c == -525);

    /* 未注册槽位回 rejoin_req=true。 */
    data = make_s_data(4U, false, TEST_AREA_ID, 0x4004U, 2500, 5000U, 0x0055U, 0U);
    CHECK(intra_area_mgr_on_s_data(&mgr, &data, 15, &ack));
    CHECK(ack.rejoin_req);
    CHECK(ack.slot_id == 4U);
    CHECK(ack.echo_seq_low == 0x55U);
    CHECK(ack.assigned_subslot == 0U);
    CHECK(ack.phase_err_ticks == 15);
    CHECK(!mgr.slots[4].pending);

    /* 已占槽但 sensor_id 不匹配回 rejoin_req=true 且不污染原槽位。 */
    data = make_s_data(0U, false, TEST_AREA_ID, 0x4999U, 8888, 1111U, 0x0077U, 0U);
    CHECK(intra_area_mgr_on_s_data(&mgr, &data, -9, &ack));
    CHECK(ack.rejoin_req);
    CHECK(ack.slot_id == 0U);
    CHECK(ack.echo_seq_low == 0x77U);
    CHECK(ack.assigned_subslot == 0U);
    CHECK(ack.phase_err_ticks == -9);
    CHECK(mgr.slots[0].record.temp_centi_c == -525);
}

static void test_l2_duplicate_idempotency(void)
{
    intra_area_mgr_t mgr;
    proto_join_rsp_t rsp;
    proto_s_data_t data;
    proto_s_ack_t ack;
    proto_record_t rec;
    intra_area_snap_t snap;
    uint16_t ver_before;

    CHECK(intra_area_mgr_init(&mgr, TEST_AREA_ID));
    CHECK(join_sensor(&mgr, 0x5001U, false, 0, &rsp));

    data = make_s_data(0U, false, TEST_AREA_ID, 0x5001U, 2345, 4500U, 42U, 0U);
    CHECK(intra_area_mgr_on_s_data(&mgr, &data, 0, &ack));
    CHECK(!ack.rejoin_req);
    ver_before = mgr.slots[0].ver;

    CHECK(intra_area_mgr_tick(&mgr, 11U) == 0U);
    CHECK(mgr.slots[0].wait_age_sec == 11U);
    CHECK(mgr.slots[0].age_rem_sec == 5U);

    /* 同 seq12 L2 重传：不覆写温度、不重置 wait_age_sec/age_rem_sec、不增 ver。 */
    data = make_s_data(0U, true, TEST_AREA_ID, 0x5001U, 9999, 9999U, 42U, 0U);
    CHECK(intra_area_mgr_on_s_data(&mgr, &data, 20, &ack));
    CHECK(!ack.rejoin_req);
    CHECK(ack.echo_seq_low == 42U);
    CHECK(ack.assigned_subslot == proto_local_sf_nom(TEST_AREA_ID, 0U));
    CHECK(ack.phase_err_ticks == 20);
    CHECK(mgr.slots[0].ver == ver_before);
    CHECK(mgr.slots[0].record.temp_centi_c == 2345);
    CHECK(mgr.slots[0].wait_age_sec == 11U);
    CHECK(mgr.slots[0].age_rem_sec == 5U);

    /* 退役后重复 seq12 到达：绝不重新置 pending=true。 */
    CHECK(intra_area_mgr_pick_pending(&mgr, 1U, 0U, &rec, &snap) == 1U);
    CHECK(intra_area_mgr_retire_snapshot(&mgr, &snap));
    CHECK(!mgr.slots[0].pending);
    CHECK(intra_area_mgr_on_s_data(&mgr, &data, 0, &ack));
    CHECK(!ack.rejoin_req);
    CHECK(!mgr.slots[0].pending);
    CHECK(mgr.slots[0].ver == ver_before);
}

static void test_snapshot_version_retire_and_wrap(void)
{
    intra_area_mgr_t mgr;
    proto_join_rsp_t rsp;
    proto_s_data_t data;
    proto_s_ack_t ack;
    proto_record_t rec;
    intra_area_snap_t old_snap;
    intra_area_snap_t new_snap;

    CHECK(intra_area_mgr_init(&mgr, TEST_AREA_ID));
    CHECK(join_sensor(&mgr, 0x6001U, false, 0, &rsp));

    /* 首包 seq=10 -> pick 锁存 old_snap。 */
    data = make_s_data(0U, false, TEST_AREA_ID, 0x6001U, 2100, 4000U, 10U, 0U);
    CHECK(intra_area_mgr_on_s_data(&mgr, &data, 0, &ack));
    CHECK(intra_area_mgr_pick_pending(&mgr, 1U, 0U, &rec, &old_snap) == 1U);
    CHECK(rec.temp_centi_c == 2100);
    CHECK(old_snap.slot_id == 0U);

    /* 模拟 BUSY_HOLD 退避期间同槽新样本到达，ver 递增覆盖。 */
    data = make_s_data(0U, false, TEST_AREA_ID, 0x6001U, 3200, 4100U, 11U, 0U);
    CHECK(intra_area_mgr_on_s_data(&mgr, &data, 0, &ack));

    /* 迟到旧批次试图退役：必须失败且保留新样本 pending=true。 */
    CHECK(!intra_area_mgr_retire_snapshot(&mgr, &old_snap));
    CHECK(mgr.slots[0].pending);
    CHECK(mgr.slots[0].record.temp_centi_c == 3200);

    /* 重新 pick 拿到新版本与新温度并精准退役。 */
    CHECK(intra_area_mgr_pick_pending(&mgr, 1U, 0U, &rec, &new_snap) == 1U);
    CHECK(rec.temp_centi_c == 3200);
    CHECK(new_snap.snap_ver == (uint16_t)(old_snap.snap_ver + 1U));
    CHECK(intra_area_mgr_retire_snapshot(&mgr, &new_snap));
    CHECK(!mgr.slots[0].pending);

    /* 验证 ver == 65535 -> 0 回绕边界。 */
    mgr.slots[0].ver = UINT16_MAX;
    data = make_s_data(0U, false, TEST_AREA_ID, 0x6001U, 4100, 4200U, 12U, 0U);
    CHECK(intra_area_mgr_on_s_data(&mgr, &data, 0, &ack));
    CHECK(mgr.slots[0].ver == 0U);
    old_snap.slot_id = 0U;
    old_snap.snap_ver = UINT16_MAX;
    CHECK(!intra_area_mgr_retire_snapshot(&mgr, &old_snap));
    CHECK(mgr.slots[0].pending);
    new_snap.slot_id = 0U;
    new_snap.snap_ver = 0U;
    CHECK(intra_area_mgr_retire_snapshot(&mgr, &new_snap));
    CHECK(!mgr.slots[0].pending);
}

static void test_pick_order_exclude_and_retire_batch(void)
{
    intra_area_mgr_t mgr;
    proto_join_rsp_t rsp;
    proto_s_data_t data;
    proto_s_ack_t ack;
    proto_record_t recs[4];
    intra_area_snap_t snaps[4];
    uint8_t i;

    CHECK(intra_area_mgr_init(&mgr, TEST_AREA_ID));
    for (i = 0U; i < 4U; i++)
    {
        CHECK(join_sensor(&mgr, (uint16_t)(0x7000U + i), false, 0, &rsp));
    }

    /* slot 2 先到（最老：15 s）。 */
    data = make_s_data(2U, false, TEST_AREA_ID, 0x7002U, 2002, 5000U, 1U, 0U);
    CHECK(intra_area_mgr_on_s_data(&mgr, &data, 0, &ack));
    CHECK(intra_area_mgr_tick(&mgr, 5U) == 0U);

    /* slot 1 与 slot 3 同龄到达（10 s），按 slot_id 升序应为 1 在 3 前。 */
    data = make_s_data(3U, false, TEST_AREA_ID, 0x7003U, 2003, 5000U, 1U, 0U);
    CHECK(intra_area_mgr_on_s_data(&mgr, &data, 0, &ack));
    data = make_s_data(1U, false, TEST_AREA_ID, 0x7001U, 2001, 5000U, 1U, 0U);
    CHECK(intra_area_mgr_on_s_data(&mgr, &data, 0, &ack));
    CHECK(intra_area_mgr_tick(&mgr, 10U) == 0U);

    /* slot 0 最后到（0 s）。 */
    data = make_s_data(0U, false, TEST_AREA_ID, 0x7000U, 2000, 5000U, 1U, 0U);
    CHECK(intra_area_mgr_on_s_data(&mgr, &data, 0, &ack));

    CHECK(intra_area_mgr_pending_count(&mgr) == 4U);
    CHECK(intra_area_mgr_max_wait_age_sec(&mgr) == 15U);

    /* 全量选取验证排序：2 -> 1 -> 3 -> 0。 */
    CHECK(intra_area_mgr_pick_pending(&mgr, 4U, 0U, recs, snaps) == 4U);
    CHECK(snaps[0].slot_id == 2U);
    CHECK(snaps[1].slot_id == 1U);
    CHECK(snaps[2].slot_id == 3U);
    CHECK(snaps[3].slot_id == 0U);

    /* max_count 截断与 exclude_slot_mask 跳过 slot 2。 */
    CHECK(intra_area_mgr_pick_pending(&mgr,
                                      2U,
                                      (uint16_t)(1U << 2U),
                                      recs,
                                      snaps) == 2U);
    CHECK(snaps[0].slot_id == 1U);
    CHECK(snaps[1].slot_id == 3U);

    /* 批量退役：先让 slot 1 被新包覆盖，retire_batch 应只退役 slot 3。 */
    data = make_s_data(1U, false, TEST_AREA_ID, 0x7001U, 2999, 5000U, 2U, 0U);
    CHECK(intra_area_mgr_on_s_data(&mgr, &data, 0, &ack));
    CHECK(intra_area_mgr_retire_batch(&mgr, snaps, 2U) == 1U);
    CHECK(mgr.slots[1].pending);
    CHECK(mgr.slots[1].record.temp_centi_c == 2999);
    CHECK(!mgr.slots[3].pending);
    CHECK(intra_area_mgr_pending_count(&mgr) == 3U);
}

static void test_tick_aging_and_expiry(void)
{
    intra_area_mgr_t mgr;
    proto_join_rsp_t rsp;
    proto_s_data_t data;
    proto_s_ack_t ack;
    uint16_t ver_before;
    uint8_t sec;

    CHECK(intra_area_mgr_init(&mgr, TEST_AREA_ID));
    CHECK(join_sensor(&mgr, 0x8001U, false, 0, &rsp));

    /* 逐秒 tick 89 次：age4==14、wait_age_sec==89 仍 pending；第 90 次淘汰。 */
    data = make_s_data(0U, false, TEST_AREA_ID, 0x8001U, 2500, 5000U, 1U, 0U);
    CHECK(intra_area_mgr_on_s_data(&mgr, &data, 0, &ack));
    ver_before = mgr.slots[0].ver;

    for (sec = 0U; sec < 89U; sec++)
    {
        CHECK(intra_area_mgr_tick(&mgr, 1U) == 0U);
    }

    CHECK(mgr.slots[0].pending);
    CHECK(mgr.slots[0].record.age4 == 14U);
    CHECK(mgr.slots[0].wait_age_sec == 89U);
    CHECK(mgr.slots[0].age_rem_sec == 5U);
    CHECK(intra_area_mgr_tick(&mgr, 1U) == 1U);
    CHECK(!mgr.slots[0].pending);
    CHECK(mgr.slots[0].wait_age_sec == 0U);
    CHECK(mgr.slots[0].age_rem_sec == 0U);
    CHECK(mgr.slots[0].ver == (uint16_t)(ver_before + 1U));
    CHECK(mgr.dropped_expired_count == 1U);

    /* 大步长 delta_sec = 6 / 30 / UINT32_MAX 无溢出。 */
    data = make_s_data(0U, false, TEST_AREA_ID, 0x8001U, 2500, 5000U, 2U, 0U);
    CHECK(intra_area_mgr_on_s_data(&mgr, &data, 0, &ack));
    CHECK(intra_area_mgr_tick(&mgr, 6U) == 0U);
    CHECK(mgr.slots[0].record.age4 == 1U);
    CHECK(intra_area_mgr_tick(&mgr, 30U) == 0U);
    CHECK(mgr.slots[0].record.age4 == 6U);
    CHECK(intra_area_mgr_tick(&mgr, UINT32_MAX) == 1U);
    CHECK(!mgr.slots[0].pending);
    CHECK(mgr.dropped_expired_count == 2U);

    /* 初始 age4=12（72 s）在 18 s 后精确淘汰。 */
    data = make_s_data(0U, false, TEST_AREA_ID, 0x8001U, 2500, 5000U, 3U, 12U);
    CHECK(intra_area_mgr_on_s_data(&mgr, &data, 0, &ack));
    CHECK(intra_area_mgr_tick(&mgr, 17U) == 0U);
    CHECK(mgr.slots[0].pending);
    CHECK(mgr.slots[0].record.age4 == 14U);
    CHECK(intra_area_mgr_tick(&mgr, 1U) == 1U);
    CHECK(!mgr.slots[0].pending);
    CHECK(mgr.dropped_expired_count == 3U);

    /* 已过期 age4=15 入站帧直接淘汰并仍回常规 S_ACK。 */
    data = make_s_data(0U, false, TEST_AREA_ID, 0x8001U, 2500, 5000U, 4U, 15U);
    ver_before = mgr.slots[0].ver;
    CHECK(intra_area_mgr_on_s_data(&mgr, &data, 33, &ack));
    CHECK(!ack.rejoin_req);
    CHECK(ack.echo_seq_low == 4U);
    CHECK(ack.phase_err_ticks == 33);
    CHECK(!mgr.slots[0].pending);
    CHECK(mgr.slots[0].ver == (uint16_t)(ver_before + 1U));
    CHECK(mgr.dropped_expired_count == 4U);
}

static void test_evict_and_reuse(void)
{
    intra_area_mgr_t mgr;
    proto_join_rsp_t rsp;
    proto_s_data_t data;
    proto_s_ack_t ack;
    proto_record_t rec;
    intra_area_snap_t old_snap;

    CHECK(intra_area_mgr_init(&mgr, TEST_AREA_ID));
    CHECK(join_sensor(&mgr, 0x9001U, false, 0, &rsp));
    CHECK(join_sensor(&mgr, 0x9002U, false, 0, &rsp));
    data = make_s_data(0U, false, TEST_AREA_ID, 0x9001U, 2400, 5000U, 5U, 0U);
    CHECK(intra_area_mgr_on_s_data(&mgr, &data, 0, &ack));
    CHECK(intra_area_mgr_pick_pending(&mgr, 1U, 0U, &rec, &old_snap) == 1U);

    CHECK(intra_area_mgr_evict_slot(&mgr, 0U));
    CHECK(!intra_area_mgr_evict_slot(&mgr, 0U));
    CHECK(intra_area_mgr_active_count(&mgr) == 1U);
    CHECK(intra_area_mgr_occupied_mask(&mgr) == (uint16_t)(1U << 1U));
    CHECK(intra_area_mgr_find_slot(&mgr, 0x9001U) == INTRA_AREA_INVALID_SLOT);
    CHECK(!intra_area_mgr_retire_snapshot(&mgr, &old_snap));

    /* 新传感器复用释放的槽位 0，且旧快照仍无法误退役新样本。 */
    CHECK(join_sensor(&mgr, 0x9003U, false, 0, &rsp));
    CHECK(rsp.accepted);
    CHECK(rsp.slot_id == 0U);
    CHECK(intra_area_mgr_active_count(&mgr) == 2U);
    data = make_s_data(0U, false, TEST_AREA_ID, 0x9003U, 3100, 5200U, 0U, 0U);
    CHECK(intra_area_mgr_on_s_data(&mgr, &data, 0, &ack));
    CHECK(!ack.rejoin_req);
    CHECK(!intra_area_mgr_retire_snapshot(&mgr, &old_snap));
    CHECK(mgr.slots[0].pending);
    CHECK(mgr.slots[0].record.temp_centi_c == 3100);
}

int main(void)
{
    test_budget_and_null_guards();
    test_join_capacity_and_idempotent_rejoin();
    test_build_bcn_and_free_l2_offset();
    test_s_data_raw_crc_and_rejoin();
    test_l2_duplicate_idempotency();
    test_snapshot_version_retire_and_wrap();
    test_pick_order_exclude_and_retire_batch();
    test_tick_aging_and_expiry();
    test_evict_and_reuse();

    if (g_failures != 0)
    {
        fprintf(stderr, "intra_area_mgr_test: FAIL (%d failures)\n",
                g_failures);
        return 1;
    }

    printf("intra_area_mgr_test: PASS\n");
    return 0;
}
