#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "proto_v3.h"

static void check(bool condition, const char *message)
{
    if (!condition)
    {
        fprintf(stderr, "FAIL: %s\n", message);
        exit(EXIT_FAILURE);
    }
}

/* 逐位参考实现：用于交叉校验 64 字节半字节查表版 CRC-32。 */
static uint32_t ref_crc32_bitwise(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFUL;
    size_t i;
    uint8_t bit;

    for (i = 0U; i < len; i++)
    {
        crc ^= (uint32_t)data[i];
        for (bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 1UL) != 0UL)
            {
                crc = (crc >> 1U) ^ 0xEDB88320UL;
            }
            else
            {
                crc >>= 1U;
            }
        }
    }

    return crc ^ 0xFFFFFFFFUL;
}

static void test_crc16_ccitt(void)
{
    static const uint8_t vec[] = { '1', '2', '3', '4', '5', '6', '7', '8', '9' };
    static const uint8_t single[] = { 0xA5U };
    static const uint8_t zero[] = { 0x00U };
    uint8_t flipped[sizeof(vec)];
    uint16_t baseline;
    size_t byte_idx;
    uint8_t bit_idx;

    baseline = proto_crc16_ccitt(vec, sizeof(vec));
    check(baseline == 0x29B1U, "CRC-16/CCITT-FALSE vector '123456789'");

    check(proto_crc16_ccitt(vec, 0U) == 0xFFFFU, "CRC-16 empty buffer");
    check(proto_crc16_ccitt(NULL, 0U) == 0xFFFFU, "CRC-16 NULL + len 0");
    check(proto_crc16_ccitt(NULL, 4U) == 0xFFFFU, "CRC-16 NULL + len > 0");
    check(proto_crc16_ccitt(single, 1U) == 0x04BFU, "CRC-16 single byte 0xA5");
    check(proto_crc16_ccitt(zero, 1U) == 0xE1F0U, "CRC-16 single byte 0x00");

    for (byte_idx = 0U; byte_idx < sizeof(vec); byte_idx++)
    {
        for (bit_idx = 0U; bit_idx < 8U; bit_idx++)
        {
            memcpy(flipped, vec, sizeof(vec));
            flipped[byte_idx] ^= (uint8_t)(1U << bit_idx);
            check(proto_crc16_ccitt(flipped, sizeof(flipped)) != baseline,
                  "CRC-16 single-bit flip must change CRC");
        }
    }
}

static void test_crc32_ieee(void)
{
    static const uint8_t vec[] = { '1', '2', '3', '4', '5', '6', '7', '8', '9' };
    uint8_t pattern[64];
    size_t len;
    size_t i;

    check(proto_crc32_ieee(vec, sizeof(vec)) == 0xCBF43926UL,
          "CRC-32 IEEE vector '123456789'");
    check(proto_crc32_ieee(vec, 0U) == 0x00000000UL, "CRC-32 empty buffer");
    check(proto_crc32_ieee(NULL, 0U) == 0x00000000UL, "CRC-32 NULL + len 0");
    check(proto_crc32_ieee(NULL, 8U) == 0x00000000UL, "CRC-32 NULL + len > 0");

    for (i = 0U; i < sizeof(pattern); i++)
    {
        pattern[i] = (uint8_t)((i * 37U + 0x5AU) & 0xFFU);
    }

    for (len = 1U; len <= sizeof(pattern); len++)
    {
        uint32_t got = proto_crc32_ieee(pattern, len);
        uint32_t exp = ref_crc32_bitwise(pattern, len);

        check(got == exp, "CRC-32 nibble table matches bitwise reference");
    }
}

static void test_clamp_phase_err_ticks(void)
{
    check(proto_clamp_phase_err_ticks(0) == 0, "clamp 0");
    check(proto_clamp_phase_err_ticks(1) == 1, "clamp 1");
    check(proto_clamp_phase_err_ticks(-1) == -1, "clamp -1");
    check(proto_clamp_phase_err_ticks(32767) == 32767, "clamp 32767");
    check(proto_clamp_phase_err_ticks(-32768) == -32768, "clamp -32768");
    check(proto_clamp_phase_err_ticks(32768) == 32767, "clamp 32768 -> max");
    check(proto_clamp_phase_err_ticks(-32769) == -32768,
          "clamp -32769 -> min");
    check(proto_clamp_phase_err_ticks(INT32_MAX) == INT16_MAX,
          "clamp INT32_MAX -> INT16_MAX");
    check(proto_clamp_phase_err_ticks(INT32_MIN) == INT16_MIN,
          "clamp INT32_MIN -> INT16_MIN");
}

static void test_peek_frame_type(void)
{
    uint8_t ftype;
    uint8_t low5;
    proto_frame_type_t out;
    uint8_t dummy[1] = { 0x00U };

    for (ftype = 0U; ftype < 8U; ftype++)
    {
        for (low5 = 0U; low5 < 32U; low5++)
        {
            uint8_t buf[2];

            buf[0] = (uint8_t)((ftype << PROTO_FRAME_TYPE_SHIFT) | low5);
            buf[1] = 0xAAU;
            out = (proto_frame_type_t)0xFFU;
            check(proto_peek_frame_type(buf, sizeof(buf), &out),
                  "peek valid frame type");
            check(out == (proto_frame_type_t)ftype, "peek exact frame type");
        }
    }

    out = PROTO_FRAME_KEEPALIVE_PROBE;
    check(!proto_peek_frame_type(NULL, 1U, &out), "peek rejects NULL buf");
    check(out == PROTO_FRAME_KEEPALIVE_PROBE, "sentinel unchanged on NULL buf");

    out = PROTO_FRAME_AREA_BCN;
    check(!proto_peek_frame_type(dummy, 0U, &out), "peek rejects len 0");
    check(out == PROTO_FRAME_AREA_BCN, "sentinel unchanged on len 0");

    check(!proto_peek_frame_type(dummy, 1U, NULL), "peek rejects NULL type");
}

static void test_le_helpers(void)
{
    uint8_t buf[4];

    proto_put_u16_le(NULL, 0x1234U);
    proto_put_i16_le(NULL, -100);
    proto_put_u32_le(NULL, 0x12345678UL);
    check(proto_get_u16_le(NULL) == 0U, "get_u16_le NULL returns 0");
    check(proto_get_i16_le(NULL) == 0, "get_i16_le NULL returns 0");
    check(proto_get_u32_le(NULL) == 0UL, "get_u32_le NULL returns 0");

    proto_put_u16_le(buf, 0xBEEFU);
    check((buf[0] == 0xEFU) && (buf[1] == 0xBEU), "put_u16_le byte order");
    check(proto_get_u16_le(buf) == 0xBEEFU, "get_u16_le roundtrip");

    proto_put_i16_le(buf, -1525);
    check(proto_get_i16_le(buf) == -1525, "i16_le roundtrip -1525");
    check((buf[0] == 0x0BU) && (buf[1] == 0xFAU), "put_i16_le -1525 bytes");

    proto_put_i16_le(buf, INT16_MIN);
    check(proto_get_i16_le(buf) == INT16_MIN, "i16_le roundtrip INT16_MIN");
    check((buf[0] == 0x00U) && (buf[1] == 0x80U), "put_i16_le INT16_MIN bytes");

    proto_put_i16_le(buf, INT16_MAX);
    check(proto_get_i16_le(buf) == INT16_MAX, "i16_le roundtrip INT16_MAX");

    proto_put_u32_le(buf, 0x12345678UL);
    check((buf[0] == 0x78U) && (buf[1] == 0x56U) &&
          (buf[2] == 0x34U) && (buf[3] == 0x12U), "put_u32_le byte order");
    check(proto_get_u32_le(buf) == 0x12345678UL, "get_u32_le roundtrip");
}

static void test_seq12_age4(void)
{
    static const uint16_t seq_cases[] = { 0U, 1U, 0x05A5U, 4095U };
    size_t i;
    uint8_t age;
    uint16_t out_seq;
    uint8_t out_age;
    uint16_t packed;

    for (i = 0U; i < sizeof(seq_cases) / sizeof(seq_cases[0]); i++)
    {
        for (age = 0U; age <= PROTO_AGE4_MAX; age++)
        {
            packed = proto_pack_seq12_age4(seq_cases[i], age);
            out_seq = 0xFFFFU;
            out_age = 0xFFU;
            proto_unpack_seq12_age4(packed, &out_seq, &out_age);
            check(out_seq == seq_cases[i], "seq12 roundtrip");
            check(out_age == age, "age4 roundtrip");
        }
    }

    packed = proto_pack_seq12_age4(0xF123U, 0xF9U);
    check(packed == 0x1239U, "pack_seq12_age4 masks overflow bits");

    out_seq = 0U;
    out_age = 0U;
    proto_unpack_seq12_age4(packed, &out_seq, NULL);
    check(out_seq == 0x0123U, "unpack optional NULL age4");
    proto_unpack_seq12_age4(packed, NULL, &out_age);
    check(out_age == 0x09U, "unpack optional NULL seq12");
    proto_unpack_seq12_age4(packed, NULL, NULL);
}

static void test_record_codec(void)
{
    static const int16_t temp_cases[] = { -1525, INT16_MIN, 0, INT16_MAX };
    static const uint8_t expected_wire[PROTO_RECORD_SIZE] =
    {
        0x02U, 0x01U, 0x04U, 0x03U, 0x0BU,
        0xFAU, 0x2EU, 0x16U, 0xCDU, 0xABU
    };
    uint8_t wire[PROTO_RECORD_SIZE];
    proto_record_t src;
    proto_record_t dst;
    size_t i;
    uint8_t age;

    src.area_id = 0x0102U;
    src.sensor_id = 0x0304U;
    src.temp_centi_c = -1525;
    src.hum_centi_pct = 5678U;
    src.seq12 = 0x0ABCU;
    src.age4 = 0x0DU;

    check(proto_record_encode(&src, wire), "record encode valid wire vector");
    check(memcmp(wire, expected_wire, PROTO_RECORD_SIZE) == 0,
          "record wire bytes match LE layout");

    memset(&dst, 0, sizeof(dst));
    check(proto_record_decode(wire, &dst), "record decode valid wire vector");
    check(dst.area_id == src.area_id, "decoded area_id");
    check(dst.sensor_id == src.sensor_id, "decoded sensor_id");
    check(dst.temp_centi_c == src.temp_centi_c, "decoded temp_centi_c");
    check(dst.hum_centi_pct == src.hum_centi_pct, "decoded hum_centi_pct");
    check(dst.seq12 == src.seq12, "decoded seq12");
    check(dst.age4 == src.age4, "decoded age4");

    for (i = 0U; i < sizeof(temp_cases) / sizeof(temp_cases[0]); i++)
    {
        for (age = 0U; age <= PROTO_AGE4_MAX; age++)
        {
            src.temp_centi_c = temp_cases[i];
            src.seq12 = PROTO_SEQ12_MAX;
            src.age4 = age;

            check(proto_record_encode(&src, wire), "record encode sweep");
            memset(&dst, 0, sizeof(dst));
            check(proto_record_decode(wire, &dst), "record decode sweep");
            check(dst.temp_centi_c == temp_cases[i], "temp sweep roundtrip");
            check(dst.seq12 == PROTO_SEQ12_MAX, "seq12 max sweep roundtrip");
            check(dst.age4 == age, "age4 sweep roundtrip");
        }
    }

    check(!proto_record_encode(NULL, wire), "encode rejects NULL rec");
    check(!proto_record_encode(&src, NULL), "encode rejects NULL out");
    check(!proto_record_decode(NULL, &dst), "decode rejects NULL in");
    check(!proto_record_decode(wire, NULL), "decode rejects NULL rec");

    src.seq12 = PROTO_SEQ12_MAX + 1U;
    src.age4 = 0U;
    check(!proto_record_encode(&src, wire), "encode rejects seq12=4096");

    src.seq12 = 0U;
    src.age4 = PROTO_AGE4_MAX + 1U;
    check(!proto_record_encode(&src, wire), "encode rejects age4=16");
}

static void test_record_advance_age(void)
{
    proto_record_t rec;
    uint8_t step;

    memset(&rec, 0, sizeof(rec));
    check(!proto_record_advance_age(NULL, 6U), "advance_age rejects NULL");

    rec.age4 = 0U;
    check(proto_record_advance_age(&rec, 0U), "delta 0 keeps alive");
    check(rec.age4 == 0U, "delta 0 leaves age4 unchanged");
    check(proto_record_advance_age(&rec, 5U), "delta 5 keeps alive");
    check(rec.age4 == 0U, "delta 5 leaves age4 unchanged");

    for (step = 1U; step <= 14U; step++)
    {
        check(proto_record_advance_age(&rec, PROTO_AGE_STEP_SEC),
              "step 1..14 stays alive");
        check(rec.age4 == step, "age4 increments by 1 per 6 s");
    }

    check(!proto_record_advance_age(&rec, PROTO_AGE_STEP_SEC),
          "step 14->15 expires record");
    check(rec.age4 == PROTO_AGE4_MAX, "expired age4 clamped to 15");

    check(!proto_record_advance_age(&rec, 0U),
          "already expired age4=15 with delta=0 returns false");
    check(rec.age4 == PROTO_AGE4_MAX, "already expired stays at 15");

    rec.age4 = 20U;
    check(!proto_record_advance_age(&rec, 0U),
          "out-of-range age4=20 with delta=0 returns false");
    check(rec.age4 == PROTO_AGE4_MAX, "out-of-range age4 clamped to 15");

    rec.age4 = 0U;
    check(proto_record_advance_age(&rec, 84U), "84 s from 0 stays alive");
    check(rec.age4 == 14U, "84 s advances to 14");

    rec.age4 = 0U;
    check(!proto_record_advance_age(&rec, PROTO_RECORD_MAX_AGE_SEC),
          "90 s from 0 expires immediately");
    check(rec.age4 == PROTO_AGE4_MAX, "90 s clamps age4 to 15");

    rec.age4 = 0U;
    check(!proto_record_advance_age(&rec, UINT32_MAX),
          "UINT32_MAX from 0 expires overflow-safely");
    check(rec.age4 == PROTO_AGE4_MAX, "UINT32_MAX clamps age4 to 15");

    rec.age4 = 1U;
    check(!proto_record_advance_age(&rec, UINT32_MAX),
          "UINT32_MAX from 1 expires overflow-safely");
    check(rec.age4 == PROTO_AGE4_MAX, "UINT32_MAX from 1 clamps age4 to 15");
}

static void test_s_data_codec(void)
{
    proto_s_data_t src;
    proto_s_data_t dst;
    proto_s_data_t sentinel;
    uint8_t wire[PROTO_S_DATA_LEN];
    uint8_t corrupted[PROTO_S_DATA_LEN];
    uint8_t slot;
    uint8_t retry;
    size_t byte_idx;
    uint8_t bit_idx;
    size_t encoded_len;

    memset(&sentinel, 0x5A, sizeof(sentinel));
    memset(&src, 0, sizeof(src));
    src.record.area_id = 0x1002U;
    src.record.sensor_id = 0x2005U;
    src.record.temp_centi_c = -1525;
    src.record.hum_centi_pct = 6234U;
    src.record.seq12 = PROTO_SEQ12_MAX;
    src.record.age4 = 14U;

    for (slot = 0U; slot < PROTO_MAX_SENSORS_PER_AREA; slot++)
    {
        for (retry = 0U; retry < 2U; retry++)
        {
            src.slot_id = slot;
            src.is_l2_retry = (retry != 0U);
            encoded_len = proto_encode_s_data(&src, wire, sizeof(wire));
            check(encoded_len == PROTO_S_DATA_LEN, "encode S_DATA len 13");

            memset(&dst, 0, sizeof(dst));
            check(proto_decode_s_data(wire, encoded_len, &dst),
                  "decode S_DATA valid");
            check(dst.slot_id == src.slot_id, "S_DATA slot_id roundtrip");
            check(dst.is_l2_retry == src.is_l2_retry,
                  "S_DATA is_l2_retry roundtrip");
            check(dst.record.area_id == src.record.area_id,
                  "S_DATA area_id roundtrip");
            check(dst.record.sensor_id == src.record.sensor_id,
                  "S_DATA sensor_id roundtrip");
            check(dst.record.temp_centi_c == -1525,
                  "S_DATA negative temp roundtrip");
            check(dst.record.hum_centi_pct == src.record.hum_centi_pct,
                  "S_DATA hum roundtrip");
            check(dst.record.seq12 == PROTO_SEQ12_MAX,
                  "S_DATA seq12 roundtrip");
            check(dst.record.age4 == 14U, "S_DATA age4 roundtrip");
        }
    }

    /* 校验 [1..12] 每个字节的每一比特翻转均被 CRC-16 拦截且不改写输出。 */
    src.slot_id = 3U;
    src.is_l2_retry = true;
    encoded_len = proto_encode_s_data(&src, wire, sizeof(wire));
    check(encoded_len == PROTO_S_DATA_LEN, "encode S_DATA for flip test");

    for (byte_idx = 1U; byte_idx < PROTO_S_DATA_LEN; byte_idx++)
    {
        for (bit_idx = 0U; bit_idx < 8U; bit_idx++)
        {
            memcpy(corrupted, wire, PROTO_S_DATA_LEN);
            corrupted[byte_idx] ^= (uint8_t)(1U << bit_idx);
            dst = sentinel;
            check(!proto_decode_s_data(corrupted, PROTO_S_DATA_LEN, &dst),
                  "S_DATA rejects single-bit flip in [1..12]");
            check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
                  "S_DATA sentinel unchanged on CRC error");
        }
    }

    /* 错误帧类型与非法 slot_id（9..15）必须被拒绝。 */
    memcpy(corrupted, wire, PROTO_S_DATA_LEN);
    corrupted[0] = (uint8_t)((PROTO_FRAME_S_ACK << PROTO_FRAME_TYPE_SHIFT) |
                             (3U << PROTO_SLOT_ID_SHIFT));
    dst = sentinel;
    check(!proto_decode_s_data(corrupted, PROTO_S_DATA_LEN, &dst),
          "S_DATA rejects wrong frame type");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "S_DATA sentinel unchanged on wrong type");

    for (slot = PROTO_MAX_SENSORS_PER_AREA; slot < 16U; slot++)
    {
        memcpy(corrupted, wire, PROTO_S_DATA_LEN);
        corrupted[0] = (uint8_t)((PROTO_FRAME_S_DATA << PROTO_FRAME_TYPE_SHIFT) |
                                 (slot << PROTO_SLOT_ID_SHIFT));
        dst = sentinel;
        check(!proto_decode_s_data(corrupted, PROTO_S_DATA_LEN, &dst),
              "S_DATA decode rejects slot_id 9..15");
        check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
              "S_DATA sentinel unchanged on invalid slot");
    }

    /* 边界与非法参数校验。 */
    check(proto_encode_s_data(NULL, wire, sizeof(wire)) == 0U,
          "S_DATA encode rejects NULL frame");
    check(proto_encode_s_data(&src, NULL, sizeof(wire)) == 0U,
          "S_DATA encode rejects NULL buf");
    check(proto_encode_s_data(&src, wire, PROTO_S_DATA_LEN - 1U) == 0U,
          "S_DATA encode rejects short buffer");
    src.slot_id = PROTO_MAX_SENSORS_PER_AREA;
    check(proto_encode_s_data(&src, wire, sizeof(wire)) == 0U,
          "S_DATA encode rejects slot_id=9");
    src.slot_id = 0U;
    src.record.seq12 = PROTO_SEQ12_MAX + 1U;
    check(proto_encode_s_data(&src, wire, sizeof(wire)) == 0U,
          "S_DATA encode rejects seq12=4096");

    dst = sentinel;
    check(!proto_decode_s_data(NULL, PROTO_S_DATA_LEN, &dst),
          "S_DATA decode rejects NULL buf");
    check(!proto_decode_s_data(wire, PROTO_S_DATA_LEN, NULL),
          "S_DATA decode rejects NULL frame");
    check(!proto_decode_s_data(wire, PROTO_S_DATA_LEN - 1U, &dst),
          "S_DATA decode rejects len=12");
    check(!proto_decode_s_data(wire, PROTO_S_DATA_LEN + 1U, &dst),
          "S_DATA decode rejects len=14");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "S_DATA sentinel unchanged on bad args");
}

static void test_s_ack_codec(void)
{
    static const int16_t err_cases[] = { -1200, INT16_MIN, 0, INT16_MAX };
    proto_s_ack_t src;
    proto_s_ack_t dst;
    proto_s_ack_t sentinel;
    uint8_t wire[PROTO_S_ACK_LEN];
    uint8_t bad[PROTO_S_ACK_LEN];
    uint8_t slot;
    uint8_t rejoin;
    size_t i;

    memset(&sentinel, 0xA5, sizeof(sentinel));

    for (slot = 0U; slot < PROTO_MAX_SENSORS_PER_AREA; slot++)
    {
        for (rejoin = 0U; rejoin < 2U; rejoin++)
        {
            for (i = 0U; i < sizeof(err_cases) / sizeof(err_cases[0]); i++)
            {
                src.slot_id = slot;
                src.rejoin_req = (rejoin != 0U);
                src.echo_seq_low = (uint8_t)(0x30U + slot);
                src.assigned_subslot = (uint8_t)(3U * slot);
                src.phase_err_ticks = err_cases[i];

                check(proto_encode_s_ack(&src, wire, sizeof(wire)) ==
                      PROTO_S_ACK_LEN, "encode S_ACK len 5");
                memset(&dst, 0, sizeof(dst));
                check(proto_decode_s_ack(wire, sizeof(wire), &dst),
                      "decode S_ACK valid");
                check(dst.slot_id == src.slot_id, "S_ACK slot_id roundtrip");
                check(dst.rejoin_req == src.rejoin_req,
                      "S_ACK rejoin_req roundtrip");
                check(dst.echo_seq_low == src.echo_seq_low,
                      "S_ACK echo_seq_low roundtrip");
                check(dst.assigned_subslot == src.assigned_subslot,
                      "S_ACK assigned_subslot roundtrip");
                check(dst.phase_err_ticks == err_cases[i],
                      "S_ACK phase_err_ticks roundtrip");
            }
        }
    }

    src.slot_id = 2U;
    src.rejoin_req = true;
    src.echo_seq_low = 0xFEU;
    src.assigned_subslot = 7U;
    src.phase_err_ticks = -1200;
    check(proto_encode_s_ack(&src, wire, sizeof(wire)) == PROTO_S_ACK_LEN,
          "encode S_ACK negative phase error");

    memcpy(bad, wire, PROTO_S_ACK_LEN);
    bad[0] = (uint8_t)((PROTO_FRAME_S_DATA << PROTO_FRAME_TYPE_SHIFT) |
                       (2U << PROTO_SLOT_ID_SHIFT));
    dst = sentinel;
    check(!proto_decode_s_ack(bad, sizeof(bad), &dst),
          "S_ACK rejects wrong frame type");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "S_ACK sentinel unchanged on wrong type");

    for (slot = PROTO_MAX_SENSORS_PER_AREA; slot < 16U; slot++)
    {
        memcpy(bad, wire, PROTO_S_ACK_LEN);
        bad[0] = (uint8_t)((PROTO_FRAME_S_ACK << PROTO_FRAME_TYPE_SHIFT) |
                           (slot << PROTO_SLOT_ID_SHIFT));
        dst = sentinel;
        check(!proto_decode_s_ack(bad, sizeof(bad), &dst),
              "S_ACK decode rejects slot_id 9..15");
        check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
              "S_ACK sentinel unchanged on invalid slot");
    }

    check(proto_encode_s_ack(NULL, wire, sizeof(wire)) == 0U,
          "S_ACK encode rejects NULL frame");
    check(proto_encode_s_ack(&src, NULL, sizeof(wire)) == 0U,
          "S_ACK encode rejects NULL buf");
    check(proto_encode_s_ack(&src, wire, PROTO_S_ACK_LEN - 1U) == 0U,
          "S_ACK encode rejects short buf");
    src.slot_id = PROTO_MAX_SENSORS_PER_AREA;
    check(proto_encode_s_ack(&src, wire, sizeof(wire)) == 0U,
          "S_ACK encode rejects slot_id=9");

    dst = sentinel;
    check(!proto_decode_s_ack(NULL, PROTO_S_ACK_LEN, &dst),
          "S_ACK decode rejects NULL buf");
    check(!proto_decode_s_ack(wire, PROTO_S_ACK_LEN, NULL),
          "S_ACK decode rejects NULL frame");
    check(!proto_decode_s_ack(wire, PROTO_S_ACK_LEN - 1U, &dst),
          "S_ACK decode rejects len=4");
    check(!proto_decode_s_ack(wire, PROTO_S_ACK_LEN + 1U, &dst),
          "S_ACK decode rejects len=6");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "S_ACK sentinel unchanged on bad args");
}

static void test_area_bcn_codec(void)
{
    static const uint8_t expected[PROTO_AREA_BCN_LEN] =
    {
        0x41U, 0x34U, 0x12U, 0x78U, 0x56U,
        0xFFU, 0x01U, 0x07U, 0x0CU, 0xCDU, 0xABU
    };
    proto_area_bcn_t src;
    proto_area_bcn_t dst;
    proto_area_bcn_t sentinel;
    uint8_t wire[PROTO_AREA_BCN_LEN];
    uint8_t bad[PROTO_AREA_BCN_LEN];
    uint8_t permit;

    memset(&sentinel, 0x5A, sizeof(sentinel));
    src.join_permit = true;
    src.area_id = 0x1234U;
    src.sf_idx_epoch = 0x5678U;
    src.occupied_mask = PROTO_OCCUPIED_MASK_ALL;
    src.sched_ver = 0x07U;
    src.free_l2_offset = 0x0CU;
    src.rtc_stamp = 0xABCDU;

    check(proto_encode_area_bcn(&src, wire, sizeof(wire)) == PROTO_AREA_BCN_LEN,
          "encode AREA_BCN len 11");
    check(memcmp(wire, expected, PROTO_AREA_BCN_LEN) == 0,
          "AREA_BCN wire bytes match LE layout");

    for (permit = 0U; permit < 2U; permit++)
    {
        src.join_permit = (permit != 0U);
        src.occupied_mask = (permit != 0U) ? PROTO_OCCUPIED_MASK_ALL : 0U;
        check(proto_encode_area_bcn(&src, wire, sizeof(wire)) ==
              PROTO_AREA_BCN_LEN, "encode AREA_BCN permit sweep");
        memset(&dst, 0, sizeof(dst));
        check(proto_decode_area_bcn(wire, sizeof(wire), &dst),
              "decode AREA_BCN valid");
        check(dst.join_permit == src.join_permit, "AREA_BCN join_permit");
        check(dst.area_id == src.area_id, "AREA_BCN area_id");
        check(dst.sf_idx_epoch == src.sf_idx_epoch, "AREA_BCN sf_idx_epoch");
        check(dst.occupied_mask == src.occupied_mask, "AREA_BCN occupied_mask");
        check(dst.sched_ver == src.sched_ver, "AREA_BCN sched_ver");
        check(dst.free_l2_offset == src.free_l2_offset,
              "AREA_BCN free_l2_offset");
        check(dst.rtc_stamp == src.rtc_stamp, "AREA_BCN rtc_stamp");
    }

    /* 验证 sched_ver 边界（0 和 63）可正常编解码。 */
    src.occupied_mask = 0x0055U;
    src.sched_ver = 0U;
    check(proto_encode_area_bcn(&src, wire, sizeof(wire)) == PROTO_AREA_BCN_LEN,
          "AREA_BCN encode sched_ver=0");
    memset(&dst, 0xFF, sizeof(dst));
    check(proto_decode_area_bcn(wire, sizeof(wire), &dst),
          "AREA_BCN decode sched_ver=0");
    check(dst.sched_ver == 0U, "AREA_BCN sched_ver=0 roundtrip");

    src.sched_ver = PROTO_SCHED_VER_MAX;
    check(proto_encode_area_bcn(&src, wire, sizeof(wire)) == PROTO_AREA_BCN_LEN,
          "AREA_BCN encode sched_ver=63");
    memset(&dst, 0xFF, sizeof(dst));
    check(proto_decode_area_bcn(wire, sizeof(wire), &dst),
          "AREA_BCN decode sched_ver=63");
    check(dst.sched_ver == PROTO_SCHED_VER_MAX,
          "AREA_BCN sched_ver=63 roundtrip");

    /* 拒绝错误帧类型、非零保留位 [4:1]、越界 occupied_mask 与 sched_ver。 */
    memcpy(bad, expected, sizeof(bad));
    bad[0] = (uint8_t)((PROTO_FRAME_JOIN_REQ << PROTO_FRAME_TYPE_SHIFT) | 1U);
    dst = sentinel;
    check(!proto_decode_area_bcn(bad, sizeof(bad), &dst),
          "AREA_BCN rejects wrong frame type");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "AREA_BCN sentinel unchanged on wrong type");

    memcpy(bad, expected, sizeof(bad));
    bad[0] |= (uint8_t)(1U << PROTO_SLOT_ID_SHIFT);
    dst = sentinel;
    check(!proto_decode_area_bcn(bad, sizeof(bad), &dst),
          "AREA_BCN rejects nonzero reserved bits");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "AREA_BCN sentinel unchanged on reserved bits");

    memcpy(bad, expected, sizeof(bad));
    proto_put_u16_le(&bad[5], 0x0200U);
    dst = sentinel;
    check(!proto_decode_area_bcn(bad, sizeof(bad), &dst),
          "AREA_BCN decode rejects occupied_mask=0x0200");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "AREA_BCN sentinel unchanged on bad occupied_mask");

    {
        static const uint8_t bad_sver[] = { 64U, 255U };
        uint8_t buf_sentinel[PROTO_AREA_BCN_LEN];
        size_t si;

        memset(buf_sentinel, 0xC3, sizeof(buf_sentinel));
        for (si = 0U; si < sizeof(bad_sver) / sizeof(bad_sver[0]); si++)
        {
            src.occupied_mask = 0x0055U;
            src.sched_ver = bad_sver[si];
            memcpy(wire, buf_sentinel, sizeof(wire));
            check(proto_encode_area_bcn(&src, wire, sizeof(wire)) == 0U,
                  "AREA_BCN encode rejects sched_ver > 63");
            check(memcmp(wire, buf_sentinel, sizeof(wire)) == 0,
                  "AREA_BCN buf unchanged on bad sched_ver");

            memcpy(bad, expected, sizeof(bad));
            bad[7] = bad_sver[si];
            dst = sentinel;
            check(!proto_decode_area_bcn(bad, sizeof(bad), &dst),
                  "AREA_BCN decode rejects sched_ver > 63");
            check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
                  "AREA_BCN sentinel unchanged on bad sched_ver");
        }
        src.sched_ver = 0x07U;
    }

    check(proto_encode_area_bcn(NULL, wire, sizeof(wire)) == 0U,
          "AREA_BCN encode rejects NULL frame");
    check(proto_encode_area_bcn(&src, NULL, sizeof(wire)) == 0U,
          "AREA_BCN encode rejects NULL buf");
    check(proto_encode_area_bcn(&src, wire, PROTO_AREA_BCN_LEN - 1U) == 0U,
          "AREA_BCN encode rejects short buf");
    src.occupied_mask = 0x0200U;
    check(proto_encode_area_bcn(&src, wire, sizeof(wire)) == 0U,
          "AREA_BCN encode rejects occupied_mask=0x0200");

    dst = sentinel;
    check(!proto_decode_area_bcn(NULL, PROTO_AREA_BCN_LEN, &dst),
          "AREA_BCN decode rejects NULL buf");
    check(!proto_decode_area_bcn(wire, PROTO_AREA_BCN_LEN, NULL),
          "AREA_BCN decode rejects NULL frame");
    check(!proto_decode_area_bcn(wire, PROTO_AREA_BCN_LEN - 1U, &dst),
          "AREA_BCN decode rejects short len");
    check(!proto_decode_area_bcn(wire, PROTO_AREA_BCN_LEN + 1U, &dst),
          "AREA_BCN decode rejects long len");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "AREA_BCN sentinel unchanged on bad args");
}

static void test_join_req_codec(void)
{
    static const uint8_t expected[PROTO_JOIN_REQ_LEN] =
    {
        0x61U, 0x11U, 0x22U, 0x33U, 0x44U
    };
    proto_join_req_t src;
    proto_join_req_t dst;
    proto_join_req_t sentinel;
    uint8_t wire[PROTO_JOIN_REQ_LEN];
    uint8_t bad[PROTO_JOIN_REQ_LEN];
    uint8_t rejoin;

    memset(&sentinel, 0xA5, sizeof(sentinel));
    src.is_rejoin = true;
    src.target_area_id = 0x2211U;
    src.sensor_id = 0x4433U;

    check(proto_encode_join_req(&src, wire, sizeof(wire)) == PROTO_JOIN_REQ_LEN,
          "encode JOIN_REQ len 5");
    check(memcmp(wire, expected, PROTO_JOIN_REQ_LEN) == 0,
          "JOIN_REQ wire bytes match LE layout");

    for (rejoin = 0U; rejoin < 2U; rejoin++)
    {
        src.is_rejoin = (rejoin != 0U);
        check(proto_encode_join_req(&src, wire, sizeof(wire)) ==
              PROTO_JOIN_REQ_LEN, "encode JOIN_REQ flag sweep");
        memset(&dst, 0, sizeof(dst));
        check(proto_decode_join_req(wire, sizeof(wire), &dst),
              "decode JOIN_REQ valid");
        check(dst.is_rejoin == src.is_rejoin, "JOIN_REQ is_rejoin");
        check(dst.target_area_id == src.target_area_id,
              "JOIN_REQ target_area_id");
        check(dst.sensor_id == src.sensor_id, "JOIN_REQ sensor_id");
    }

    memcpy(bad, expected, sizeof(bad));
    bad[0] = (uint8_t)((PROTO_FRAME_JOIN_RSP << PROTO_FRAME_TYPE_SHIFT) | 1U);
    dst = sentinel;
    check(!proto_decode_join_req(bad, sizeof(bad), &dst),
          "JOIN_REQ rejects wrong frame type");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "JOIN_REQ sentinel unchanged on wrong type");

    memcpy(bad, expected, sizeof(bad));
    bad[0] |= (uint8_t)(2U << PROTO_SLOT_ID_SHIFT);
    dst = sentinel;
    check(!proto_decode_join_req(bad, sizeof(bad), &dst),
          "JOIN_REQ rejects nonzero reserved bits");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "JOIN_REQ sentinel unchanged on reserved bits");

    check(proto_encode_join_req(NULL, wire, sizeof(wire)) == 0U,
          "JOIN_REQ encode rejects NULL frame");
    check(proto_encode_join_req(&src, NULL, sizeof(wire)) == 0U,
          "JOIN_REQ encode rejects NULL buf");
    check(proto_encode_join_req(&src, wire, PROTO_JOIN_REQ_LEN - 1U) == 0U,
          "JOIN_REQ encode rejects short buf");

    dst = sentinel;
    check(!proto_decode_join_req(NULL, PROTO_JOIN_REQ_LEN, &dst),
          "JOIN_REQ decode rejects NULL buf");
    check(!proto_decode_join_req(wire, PROTO_JOIN_REQ_LEN, NULL),
          "JOIN_REQ decode rejects NULL frame");
    check(!proto_decode_join_req(wire, PROTO_JOIN_REQ_LEN - 1U, &dst),
          "JOIN_REQ decode rejects short len");
    check(!proto_decode_join_req(wire, PROTO_JOIN_REQ_LEN + 1U, &dst),
          "JOIN_REQ decode rejects long len");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "JOIN_REQ sentinel unchanged on bad args");
}

static void test_join_rsp_codec(void)
{
    static const uint8_t expected_accept[PROTO_JOIN_RSP_LEN] =
    {
        0x91U, 0x02U, 0x01U, 0x04U, 0x03U, 0x1AU, 0x03U, 0x50U, 0xFBU
    };
    proto_join_rsp_t src;
    proto_join_rsp_t dst;
    proto_join_rsp_t sentinel;
    uint8_t wire[PROTO_JOIN_RSP_LEN];
    uint8_t bad[PROTO_JOIN_RSP_LEN];

    memset(&sentinel, 0x3C, sizeof(sentinel));
    src.slot_id = 8U;
    src.accepted = true;
    src.area_id = 0x0102U;
    src.sensor_id = 0x0304U;
    src.sf_nom = 26U;
    src.local_ch = 3U;
    src.phase_err_ticks = -1200;

    check(proto_encode_join_rsp(&src, wire, sizeof(wire)) == PROTO_JOIN_RSP_LEN,
          "encode JOIN_RSP accepted len 9");
    check(memcmp(wire, expected_accept, PROTO_JOIN_RSP_LEN) == 0,
          "JOIN_RSP wire bytes match LE layout");

    memset(&dst, 0, sizeof(dst));
    check(proto_decode_join_rsp(wire, sizeof(wire), &dst),
          "decode JOIN_RSP accepted");
    check(dst.slot_id == 8U, "JOIN_RSP slot_id");
    check(dst.accepted, "JOIN_RSP accepted flag");
    check(dst.area_id == 0x0102U, "JOIN_RSP area_id");
    check(dst.sensor_id == 0x0304U, "JOIN_RSP sensor_id");
    check(dst.sf_nom == 26U, "JOIN_RSP sf_nom");
    check(dst.local_ch == 3U, "JOIN_RSP local_ch");
    check(dst.phase_err_ticks == -1200, "JOIN_RSP phase_err_ticks");

    /* 拒绝响应（accepted=false）允许非配对占位字段。 */
    src.slot_id = 0U;
    src.accepted = false;
    src.sf_nom = 0xFFU;
    src.local_ch = 0xFFU;
    src.phase_err_ticks = 0;
    check(proto_encode_join_rsp(&src, wire, sizeof(wire)) == PROTO_JOIN_RSP_LEN,
          "encode JOIN_RSP rejected");
    memset(&dst, 0xFF, sizeof(dst));
    check(proto_decode_join_rsp(wire, sizeof(wire), &dst),
          "decode JOIN_RSP rejected");
    check(!dst.accepted, "JOIN_RSP rejected flag");
    check(dst.slot_id == 0U, "JOIN_RSP rejected slot_id");
    check(dst.sf_nom == 0xFFU, "JOIN_RSP rejected sf_nom preserved");
    check(dst.local_ch == 0xFFU, "JOIN_RSP rejected local_ch preserved");

    /* accepted=true 时越界 slot_id/sf_nom/local_ch 在编解码两端均须拒绝。 */
    src.accepted = true;
    src.slot_id = 9U;
    src.sf_nom = 0U;
    src.local_ch = 0U;
    check(proto_encode_join_rsp(&src, wire, sizeof(wire)) == 0U,
          "JOIN_RSP encode rejects accepted slot_id=9");

    src.slot_id = 0U;
    src.sf_nom = 30U;
    check(proto_encode_join_rsp(&src, wire, sizeof(wire)) == 0U,
          "JOIN_RSP encode rejects accepted sf_nom=30");

    src.sf_nom = 0U;
    src.local_ch = 4U;
    check(proto_encode_join_rsp(&src, wire, sizeof(wire)) == 0U,
          "JOIN_RSP encode rejects accepted local_ch=4");

    src.accepted = false;
    src.slot_id = 16U;
    check(proto_encode_join_rsp(&src, wire, sizeof(wire)) == 0U,
          "JOIN_RSP encode rejects rejected slot_id=16");

    memcpy(bad, expected_accept, sizeof(bad));
    bad[0] = (uint8_t)((PROTO_FRAME_AREA_BCN << PROTO_FRAME_TYPE_SHIFT) | 1U);
    dst = sentinel;
    check(!proto_decode_join_rsp(bad, sizeof(bad), &dst),
          "JOIN_RSP decode rejects wrong type");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "JOIN_RSP sentinel unchanged on wrong type");

    memcpy(bad, expected_accept, sizeof(bad));
    bad[0] = (uint8_t)((PROTO_FRAME_JOIN_RSP << PROTO_FRAME_TYPE_SHIFT) |
                       (9U << PROTO_SLOT_ID_SHIFT) | 1U);
    dst = sentinel;
    check(!proto_decode_join_rsp(bad, sizeof(bad), &dst),
          "JOIN_RSP decode rejects accepted slot_id=9");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "JOIN_RSP sentinel unchanged on bad slot_id");

    memcpy(bad, expected_accept, sizeof(bad));
    bad[5] = 30U;
    dst = sentinel;
    check(!proto_decode_join_rsp(bad, sizeof(bad), &dst),
          "JOIN_RSP decode rejects accepted sf_nom=30");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "JOIN_RSP sentinel unchanged on bad sf_nom");

    memcpy(bad, expected_accept, sizeof(bad));
    bad[6] = 4U;
    dst = sentinel;
    check(!proto_decode_join_rsp(bad, sizeof(bad), &dst),
          "JOIN_RSP decode rejects accepted local_ch=4");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "JOIN_RSP sentinel unchanged on bad local_ch");

    check(proto_encode_join_rsp(NULL, wire, sizeof(wire)) == 0U,
          "JOIN_RSP encode rejects NULL frame");
    check(proto_encode_join_rsp(&src, NULL, sizeof(wire)) == 0U,
          "JOIN_RSP encode rejects NULL buf");
    check(proto_encode_join_rsp(&src, wire, PROTO_JOIN_RSP_LEN - 1U) == 0U,
          "JOIN_RSP encode rejects short buf");

    dst = sentinel;
    check(!proto_decode_join_rsp(NULL, PROTO_JOIN_RSP_LEN, &dst),
          "JOIN_RSP decode rejects NULL buf");
    check(!proto_decode_join_rsp(wire, PROTO_JOIN_RSP_LEN, NULL),
          "JOIN_RSP decode rejects NULL frame");
    check(!proto_decode_join_rsp(wire, PROTO_JOIN_RSP_LEN - 1U, &dst),
          "JOIN_RSP decode rejects short len");
    check(!proto_decode_join_rsp(wire, PROTO_JOIN_RSP_LEN + 1U, &dst),
          "JOIN_RSP decode rejects long len");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "JOIN_RSP sentinel unchanged on bad args");
}

static void test_local_schedule_math(void)
{
    uint16_t area;
    uint16_t other;
    uint8_t slot;
    uint8_t attempt;
    uint8_t wbyp_count;
    uint32_t sf_idx;
    bool found_repeat;

    /* 穷举 area_id=0..23：验证信道周期、同区 27/30 无碰撞。 */
    for (area = 0U; area < 24U; area++)
    {
        uint32_t used_mask = 0UL;
        uint8_t used_count = 0U;

        check(proto_local_channel(area) == (uint8_t)(area % 4U),
              "local channel cycles 0,1,2,3");

        for (slot = 0U; slot < PROTO_MAX_SENSORS_PER_AREA; slot++)
        {
            uint8_t sf_nom = proto_local_sf_nom(area, slot);
            uint32_t bit;

            check(sf_nom < PROTO_SUPERFRAMES_PER_CYCLE,
                  "SF_nom in range 0..29");
            bit = 1UL << sf_nom;
            check((used_mask & bit) == 0UL,
                  "L1 SF_nom must not collide in same area");
            used_mask |= bit;
            used_count++;

            for (attempt = 1U; attempt <= PROTO_L2_MAX_ATTEMPTS; attempt++)
            {
                uint8_t sf_retry = proto_local_l2_retry_sf(area, slot, attempt);

                check(sf_retry < PROTO_SUPERFRAMES_PER_CYCLE,
                      "L2 retry SF in range 0..29");
                bit = 1UL << sf_retry;
                check((used_mask & bit) == 0UL,
                      "L2 retry SF must not collide with L1 or L2 in area");
                used_mask |= bit;
                used_count++;
            }
        }

        check(used_count == 27U, "exact 27 distinct SFs used per 30 s cycle");
    }

    /* 验证 12 跳复用隔离：差值 < 12 必不同频或 L1 超帧完全不相交。 */
    found_repeat = false;
    for (area = 0U; area < 24U; area++)
    {
        uint32_t l1_mask_a = 0UL;

        for (slot = 0U; slot < PROTO_MAX_SENSORS_PER_AREA; slot++)
        {
            l1_mask_a |= (1UL << proto_local_sf_nom(area, slot));
        }

        for (other = (uint16_t)(area + 1U); other < 24U; other++)
        {
            uint32_t l1_mask_b = 0UL;
            bool same_ch = (proto_local_channel(area) ==
                            proto_local_channel(other));

            for (slot = 0U; slot < PROTO_MAX_SENSORS_PER_AREA; slot++)
            {
                l1_mask_b |= (1UL << proto_local_sf_nom(other, slot));
            }

            if ((uint16_t)(other - area) < 12U)
            {
                check((!same_ch) || ((l1_mask_a & l1_mask_b) == 0UL),
                      "12-hop isolation violated for distance < 12");
            }
            else if ((uint16_t)(other - area) == 12U)
            {
                check(same_ch && (l1_mask_a == l1_mask_b),
                      "exact first repeat at distance 12 (lcm(4,3)=12)");
                found_repeat = true;
            }
        }
    }
    check(found_repeat, "verified distance-12 repeat pair");

    /* 非法槽位与非法重传次数必须返回 PROTO_INVALID_SF。 */
    check(proto_local_sf_nom(0U, 9U) == PROTO_INVALID_SF,
          "sf_nom rejects slot_id=9");
    check(proto_local_sf_nom(0U, 255U) == PROTO_INVALID_SF,
          "sf_nom rejects slot_id=255");
    check(proto_local_l2_retry_sf(0U, 9U, 1U) == PROTO_INVALID_SF,
          "l2_retry_sf rejects slot_id=9");
    check(proto_local_l2_retry_sf(0U, 255U, 1U) == PROTO_INVALID_SF,
          "l2_retry_sf rejects slot_id=255");
    check(proto_local_l2_retry_sf(0U, 0U, 0U) == PROTO_INVALID_SF,
          "l2_retry_sf rejects attempt=0");
    check(proto_local_l2_retry_sf(0U, 0U, 3U) == PROTO_INVALID_SF,
          "l2_retry_sf rejects attempt=3");
    check(proto_local_l2_retry_sf(0U, 0U, 255U) == PROTO_INVALID_SF,
          "l2_retry_sf rejects attempt=255");

    /* 验证 W_byp 超帧分布：每 30 s 周期恰有 10 个（2, 5, ..., 29）。 */
    wbyp_count = 0U;
    for (sf_idx = 0U; sf_idx < 60U; sf_idx++)
    {
        bool is_wbyp = proto_is_wbyp_superframe(sf_idx);

        check(is_wbyp == ((sf_idx % 3U) == 2U), "W_byp occurs every 3rd SF");
        if ((sf_idx < PROTO_SUPERFRAMES_PER_CYCLE) && is_wbyp)
        {
            wbyp_count++;
        }
    }
    check(wbyp_count == 10U, "exact 10 W_byp superframes per 30 s cycle");
}

static void fill_sample_agg(proto_agg_data_t *agg,
                            uint8_t count,
                            bool is_lrm,
                            bool is_bypass,
                            bool rate_200k,
                            uint8_t sched_ver)
{
    uint8_t i;

    memset(agg, 0, sizeof(*agg));
    agg->is_bypass = is_bypass;
    agg->is_lrm = is_lrm;
    agg->rate_200k = rate_200k;
    agg->sched_ver = sched_ver;
    agg->hop_dst = 0x0012U;
    agg->hop_src = 0x0011U;
    agg->batch_seq = 0xA7U;
    agg->record_count = count;

    for (i = 0U; i < count; i++)
    {
        agg->records[i].area_id = (uint16_t)(0x0100U + i);
        agg->records[i].sensor_id = (uint16_t)(0x0200U + i);
        agg->records[i].temp_centi_c = (int16_t)(-1525 + ((int16_t)i * 250));
        agg->records[i].hum_centi_pct = (uint16_t)(5000U + (i * 100U));
        agg->records[i].seq12 = (uint16_t)(4095U - i);
        agg->records[i].age4 = (uint8_t)(i & 0x0FU);
    }
}

static void check_agg_equal(const proto_agg_data_t *a,
                            const proto_agg_data_t *b)
{
    uint8_t i;

    check(a->is_bypass == b->is_bypass, "AGG_DATA is_bypass");
    check(a->is_lrm == b->is_lrm, "AGG_DATA is_lrm");
    check(a->rate_200k == b->rate_200k, "AGG_DATA rate_200k");
    check(a->sched_ver == b->sched_ver, "AGG_DATA sched_ver");
    check(a->hop_dst == b->hop_dst, "AGG_DATA hop_dst");
    check(a->hop_src == b->hop_src, "AGG_DATA hop_src");
    check(a->batch_seq == b->batch_seq, "AGG_DATA batch_seq");
    check(a->record_count == b->record_count, "AGG_DATA record_count");

    for (i = 0U; i < a->record_count; i++)
    {
        check(a->records[i].area_id == b->records[i].area_id,
              "AGG_DATA rec area_id");
        check(a->records[i].sensor_id == b->records[i].sensor_id,
              "AGG_DATA rec sensor_id");
        check(a->records[i].temp_centi_c == b->records[i].temp_centi_c,
              "AGG_DATA rec temp_centi_c");
        check(a->records[i].hum_centi_pct == b->records[i].hum_centi_pct,
              "AGG_DATA rec hum_centi_pct");
        check(a->records[i].seq12 == b->records[i].seq12,
              "AGG_DATA rec seq12");
        check(a->records[i].age4 == b->records[i].age4,
              "AGG_DATA rec age4");
    }
}

static void test_agg_data_codec(void)
{
    proto_agg_data_t src;
    proto_agg_data_t dst;
    proto_agg_data_t sentinel;
    uint8_t wire[PROTO_AGG_MAX_LEN_50K];
    uint8_t corrupted[PROTO_AGG_MAX_LEN_50K];
    uint8_t k;
    size_t len;
    size_t byte_idx;
    uint8_t bit_idx;
    uint32_t forged_crc;

    memset(&sentinel, 0x5A, sizeof(sentinel));

    /* 50 kbps 模式：k = 1..8，长度 21..91 B。 */
    for (k = 1U; k <= PROTO_AGG_MAX_RECORDS_50K; k++)
    {
        size_t exp_len = PROTO_AGG_HDR_LEN +
                         ((size_t)k * PROTO_RECORD_SIZE) +
                         PROTO_AGG_CRC32_LEN;
        bool bypass = ((k % 2U) == 0U);
        bool r200k = ((k % 3U) == 0U);
        uint8_t sver = (k == 1U) ? 0U : PROTO_SCHED_VER_MAX;

        fill_sample_agg(&src, k, false, bypass, r200k, sver);
        len = proto_encode_agg_data(&src, wire, sizeof(wire));
        check(len == exp_len, "AGG_DATA 50k encoded length");

        memset(&dst, 0xFF, sizeof(dst));
        check(proto_decode_agg_data(wire, len, &dst),
              "AGG_DATA 50k decode valid");
        check_agg_equal(&src, &dst);

        /* 未使用槽位应被清零。 */
        if (k < PROTO_AGG_MAX_RECORDS_50K)
        {
            check((dst.records[k].area_id == 0U) &&
                  (dst.records[k].sensor_id == 0U) &&
                  (dst.records[k].temp_centi_c == 0) &&
                  (dst.records[k].hum_centi_pct == 0U) &&
                  (dst.records[k].seq12 == 0U) &&
                  (dst.records[k].age4 == 0U),
                  "AGG_DATA unused record slots zeroed");
        }
    }

    /* 5 kbps LRM 模式：k = 1..4，长度 21..51 B。 */
    for (k = 1U; k <= PROTO_AGG_MAX_RECORDS_LRM; k++)
    {
        size_t exp_len = PROTO_AGG_HDR_LEN +
                         ((size_t)k * PROTO_RECORD_SIZE) +
                         PROTO_AGG_CRC32_LEN;

        fill_sample_agg(&src, k, true, true, false, 19U);
        len = proto_encode_agg_data(&src, wire, sizeof(wire));
        check(len == exp_len, "AGG_DATA LRM encoded length");

        memset(&dst, 0xFF, sizeof(dst));
        check(proto_decode_agg_data(wire, len, &dst),
              "AGG_DATA LRM decode valid");
        check_agg_equal(&src, &dst);
    }

    /* 对 k=8（91 字节 = 728 比特）执行全帧单比特翻转拦截测试。 */
    fill_sample_agg(&src, PROTO_AGG_MAX_RECORDS_50K, false, true, true, 42U);
    len = proto_encode_agg_data(&src, wire, sizeof(wire));
    check(len == PROTO_AGG_MAX_LEN_50K, "AGG_DATA k=8 length is 91 B");

    for (byte_idx = 0U; byte_idx < len; byte_idx++)
    {
        for (bit_idx = 0U; bit_idx < 8U; bit_idx++)
        {
            memcpy(corrupted, wire, len);
            corrupted[byte_idx] ^= (uint8_t)(1U << bit_idx);
            dst = sentinel;
            check(!proto_decode_agg_data(corrupted, len, &dst),
                  "AGG_DATA rejects every single-bit flip");
            check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
                  "AGG_DATA sentinel unchanged on bit flip");
        }
    }

    /* 编码侧拒绝 k=0、k=9、LRM k=5、sched_ver=64、短缓冲区、非法记录与 NULL。 */
    fill_sample_agg(&src, 1U, false, false, false, 0U);
    src.record_count = 0U;
    check(proto_encode_agg_data(&src, wire, sizeof(wire)) == 0U,
          "AGG_DATA encode rejects k=0");
    src.record_count = 9U;
    check(proto_encode_agg_data(&src, wire, sizeof(wire)) == 0U,
          "AGG_DATA encode rejects k=9");
    src.is_lrm = true;
    src.record_count = 5U;
    check(proto_encode_agg_data(&src, wire, sizeof(wire)) == 0U,
          "AGG_DATA encode rejects LRM k=5");
    src.is_lrm = false;
    src.record_count = 2U;
    src.sched_ver = PROTO_SCHED_VER_MAX + 1U;
    check(proto_encode_agg_data(&src, wire, sizeof(wire)) == 0U,
          "AGG_DATA encode rejects sched_ver=64");
    src.sched_ver = 0U;
    check(proto_encode_agg_data(&src, wire, 30U) == 0U,
          "AGG_DATA encode rejects short buffer");
    /* is_lrm 与 rate_200k 互斥，且编码失败时缓冲区须保持原状。 */
    {
        uint8_t buf_sentinel[PROTO_AGG_MAX_LEN_50K];

        memset(buf_sentinel, 0xC3, sizeof(buf_sentinel));
        fill_sample_agg(&src, 2U, true, false, true, 7U);
        memcpy(wire, buf_sentinel, sizeof(wire));
        check(proto_encode_agg_data(&src, wire, sizeof(wire)) == 0U,
              "AGG_DATA encode rejects is_lrm && rate_200k");
        check(memcmp(wire, buf_sentinel, sizeof(wire)) == 0,
              "AGG_DATA buf unchanged on mutually exclusive PHY flags");

        /* records[0] 合法而 records[1] seq12=4096：零写入返回。 */
        fill_sample_agg(&src, 2U, false, false, false, 7U);
        src.records[1].seq12 = PROTO_SEQ12_MAX + 1U;
        memcpy(wire, buf_sentinel, sizeof(wire));
        check(proto_encode_agg_data(&src, wire, sizeof(wire)) == 0U,
              "AGG_DATA encode rejects records[1] seq12=4096");
        check(memcmp(wire, buf_sentinel, sizeof(wire)) == 0,
              "AGG_DATA buf unchanged on records[1] seq12=4096");

        /* records[0] 合法而 records[1] age4=16：零写入返回。 */
        fill_sample_agg(&src, 2U, false, false, false, 7U);
        src.records[1].age4 = PROTO_AGE4_MAX + 1U;
        memcpy(wire, buf_sentinel, sizeof(wire));
        check(proto_encode_agg_data(&src, wire, sizeof(wire)) == 0U,
              "AGG_DATA encode rejects records[1] age4=16");
        check(memcmp(wire, buf_sentinel, sizeof(wire)) == 0,
              "AGG_DATA buf unchanged on records[1] age4=16");
    }
    check(proto_encode_agg_data(NULL, wire, sizeof(wire)) == 0U,
          "AGG_DATA encode rejects NULL frame");
    check(proto_encode_agg_data(&src, NULL, sizeof(wire)) == 0U,
          "AGG_DATA encode rejects NULL buf");

    /* 伪造带合法 CRC-32 的 is_lrm && rate_200k 互斥帧，解码侧必须拦截。 */
    fill_sample_agg(&src, 2U, true, false, false, 5U);
    len = proto_encode_agg_data(&src, wire, sizeof(wire));
    check(len == (PROTO_AGG_HDR_LEN + 20U + PROTO_AGG_CRC32_LEN),
          "encode base LRM k=2 frame");
    memcpy(corrupted, wire, len);
    corrupted[1] |= PROTO_AGG_FLAG_200K_MASK;
    forged_crc = proto_crc32_ieee(corrupted, len - PROTO_AGG_CRC32_LEN);
    proto_put_u32_le(&corrupted[len - PROTO_AGG_CRC32_LEN], forged_crc);
    dst = sentinel;
    check(!proto_decode_agg_data(corrupted, len, &dst),
          "AGG_DATA decode rejects forged is_lrm && rate_200k with valid CRC");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "AGG_DATA sentinel unchanged on forged mutually exclusive flags");

    /* 伪造带合法 CRC-32 的非法 LRM k=5 帧，解码侧仍必须拦截。 */
    fill_sample_agg(&src, 5U, false, false, false, 5U);
    len = proto_encode_agg_data(&src, wire, sizeof(wire));
    check(len == (PROTO_AGG_HDR_LEN + 50U + PROTO_AGG_CRC32_LEN),
          "encode base k=5 frame");
    memcpy(corrupted, wire, len);
    corrupted[1] |= PROTO_AGG_FLAG_LRM_MASK;
    forged_crc = proto_crc32_ieee(corrupted, len - PROTO_AGG_CRC32_LEN);
    proto_put_u32_le(&corrupted[len - PROTO_AGG_CRC32_LEN], forged_crc);
    dst = sentinel;
    check(!proto_decode_agg_data(corrupted, len, &dst),
          "AGG_DATA decode rejects forged LRM k=5 with valid CRC");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "AGG_DATA sentinel unchanged on forged LRM k=5");

    /* 伪造带合法 CRC-32 的 k=0 与错误帧类型帧。 */
    corrupted[0] = (uint8_t)(PROTO_FRAME_AGG_DATA << PROTO_FRAME_TYPE_SHIFT);
    corrupted[1] = 0U;
    forged_crc = proto_crc32_ieee(corrupted, PROTO_AGG_HDR_LEN);
    proto_put_u32_le(&corrupted[PROTO_AGG_HDR_LEN], forged_crc);
    dst = sentinel;
    check(!proto_decode_agg_data(corrupted, 11U, &dst),
          "AGG_DATA decode rejects k=0");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "AGG_DATA sentinel unchanged on k=0");

    memcpy(corrupted, wire, len);
    corrupted[0] = (uint8_t)((PROTO_FRAME_S_DATA << PROTO_FRAME_TYPE_SHIFT) |
                             (5U << PROTO_SLOT_ID_SHIFT));
    forged_crc = proto_crc32_ieee(corrupted, len - PROTO_AGG_CRC32_LEN);
    proto_put_u32_le(&corrupted[len - PROTO_AGG_CRC32_LEN], forged_crc);
    dst = sentinel;
    check(!proto_decode_agg_data(corrupted, len, &dst),
          "AGG_DATA decode rejects wrong frame type");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "AGG_DATA sentinel unchanged on wrong type");

    /* 伪造带合法 CRC-32 的 k=9 帧（101 B，超出 50k 上限 91 B）。 */
    {
        uint8_t oversized[PROTO_AGG_HDR_LEN + 90U + PROTO_AGG_CRC32_LEN];

        memset(oversized, 0, sizeof(oversized));
        oversized[0] = (uint8_t)((PROTO_FRAME_AGG_DATA <<
                                  PROTO_FRAME_TYPE_SHIFT) |
                                 (9U << PROTO_SLOT_ID_SHIFT));
        forged_crc = proto_crc32_ieee(oversized,
                                      sizeof(oversized) - PROTO_AGG_CRC32_LEN);
        proto_put_u32_le(&oversized[sizeof(oversized) - PROTO_AGG_CRC32_LEN],
                         forged_crc);
        dst = sentinel;
        check(!proto_decode_agg_data(oversized, sizeof(oversized), &dst),
              "AGG_DATA decode rejects forged k=9 with valid CRC");
        check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
              "AGG_DATA sentinel unchanged on forged k=9");
    }

    dst = sentinel;
    check(!proto_decode_agg_data(wire, len - 1U, &dst),
          "AGG_DATA decode rejects len-1");
    check(!proto_decode_agg_data(wire, len + 1U, &dst),
          "AGG_DATA decode rejects len+1");
    check(!proto_decode_agg_data(NULL, len, &dst),
          "AGG_DATA decode rejects NULL buf");
    check(!proto_decode_agg_data(wire, len, NULL),
          "AGG_DATA decode rejects NULL frame");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "AGG_DATA sentinel unchanged on bad lengths/NULL");
}

static void test_chain_ack_codec(void)
{
    static const proto_flow_ctrl_t flows[] =
    {
        PROTO_FLOW_OK,
        PROTO_FLOW_WARN_PACE,
        PROTO_FLOW_BUSY_HOLD
    };
    static const int16_t err_cases[] = { -1200, INT16_MIN, 0, INT16_MAX };
    proto_chain_ack_t src;
    proto_chain_ack_t dst;
    proto_chain_ack_t sentinel;
    uint8_t wire[PROTO_CHAIN_ACK_LEN];
    uint8_t bad[PROTO_CHAIN_ACK_LEN];
    size_t fi;
    uint8_t bypass;
    size_t ei;

    memset(&sentinel, 0x5A, sizeof(sentinel));

    for (fi = 0U; fi < sizeof(flows) / sizeof(flows[0]); fi++)
    {
        for (bypass = 0U; bypass < 2U; bypass++)
        {
            for (ei = 0U; ei < sizeof(err_cases) / sizeof(err_cases[0]); ei++)
            {
                src.flow_ctrl = flows[fi];
                src.is_bypass_ack = (bypass != 0U);
                src.echo_batch_seq = (uint8_t)(0x40U + fi);
                src.sched_ver = 17U;
                src.sync_level = (uint8_t)(fi + 1U);
                src.phase_err_ticks = err_cases[ei];

                check(proto_encode_chain_ack(&src, wire, sizeof(wire)) ==
                      PROTO_CHAIN_ACK_LEN, "encode CHAIN_ACK len 6");
                memset(&dst, 0xFF, sizeof(dst));
                check(proto_decode_chain_ack(wire, sizeof(wire), &dst),
                      "decode CHAIN_ACK valid");
                check(dst.flow_ctrl == src.flow_ctrl, "CHAIN_ACK flow_ctrl");
                check(dst.is_bypass_ack == src.is_bypass_ack,
                      "CHAIN_ACK is_bypass_ack");
                check(dst.echo_batch_seq == src.echo_batch_seq,
                      "CHAIN_ACK echo_batch_seq");
                check(dst.sched_ver == src.sched_ver, "CHAIN_ACK sched_ver");
                check(dst.sync_level == src.sync_level, "CHAIN_ACK sync_level");
                check(dst.phase_err_ticks == err_cases[ei],
                      "CHAIN_ACK phase_err_ticks");
            }
        }
    }

    /* 精确校验编码布局（type=6, flow=2, bypass=1 -> 0xD1）。 */
    src.flow_ctrl = PROTO_FLOW_BUSY_HOLD;
    src.is_bypass_ack = true;
    src.echo_batch_seq = 0x55U;
    src.sched_ver = 0x12U;
    src.sync_level = 0x03U;
    src.phase_err_ticks = -1200;
    check(proto_encode_chain_ack(&src, wire, sizeof(wire)) ==
          PROTO_CHAIN_ACK_LEN, "encode CHAIN_ACK wire vector");
    check((wire[0] == 0xD1U) && (wire[1] == 0x55U) && (wire[2] == 0x12U) &&
          (wire[3] == 0x03U) && (wire[4] == 0x50U) && (wire[5] == 0xFBU),
          "CHAIN_ACK wire bytes match spec");

    /* 拒绝非法 flow_ctrl=3（编码与解码）。 */
    src.flow_ctrl = (proto_flow_ctrl_t)3U;
    check(proto_encode_chain_ack(&src, wire, sizeof(wire)) == 0U,
          "CHAIN_ACK encode rejects flow_ctrl=3");

    memcpy(bad, wire, sizeof(bad));
    bad[0] = (uint8_t)((PROTO_FRAME_CHAIN_ACK << PROTO_FRAME_TYPE_SHIFT) |
                       (3U << PROTO_FLOW_CTRL_SHIFT));
    dst = sentinel;
    check(!proto_decode_chain_ack(bad, sizeof(bad), &dst),
          "CHAIN_ACK decode rejects flow_ctrl=3");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "CHAIN_ACK sentinel unchanged on flow_ctrl=3");

    /* 拒绝保留位 [2:1] 非零（0x02、0x04）。 */
    memcpy(bad, wire, sizeof(bad));
    bad[0] |= 0x02U;
    dst = sentinel;
    check(!proto_decode_chain_ack(bad, sizeof(bad), &dst),
          "CHAIN_ACK rejects reserved bit 0x02");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "CHAIN_ACK sentinel unchanged on rsv 0x02");

    memcpy(bad, wire, sizeof(bad));
    bad[0] |= 0x04U;
    dst = sentinel;
    check(!proto_decode_chain_ack(bad, sizeof(bad), &dst),
          "CHAIN_ACK rejects reserved bit 0x04");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "CHAIN_ACK sentinel unchanged on rsv 0x04");

    /* 拒绝错误帧类型、越界 sched_ver、短缓冲区、错误长度及 NULL。 */
    {
        static const uint8_t bad_sver[] = { 64U, 255U };
        uint8_t buf_sentinel[PROTO_CHAIN_ACK_LEN];
        size_t si;

        memset(buf_sentinel, 0xC3, sizeof(buf_sentinel));
        src.flow_ctrl = PROTO_FLOW_OK;
        src.sched_ver = 0U;
        check(proto_encode_chain_ack(&src, wire, sizeof(wire)) ==
              PROTO_CHAIN_ACK_LEN, "CHAIN_ACK encode sched_ver=0");
        memset(&dst, 0xFF, sizeof(dst));
        check(proto_decode_chain_ack(wire, sizeof(wire), &dst),
              "CHAIN_ACK decode sched_ver=0");
        check(dst.sched_ver == 0U, "CHAIN_ACK sched_ver=0 roundtrip");

        src.sched_ver = PROTO_SCHED_VER_MAX;
        check(proto_encode_chain_ack(&src, wire, sizeof(wire)) ==
              PROTO_CHAIN_ACK_LEN, "CHAIN_ACK encode sched_ver=63");
        memset(&dst, 0xFF, sizeof(dst));
        check(proto_decode_chain_ack(wire, sizeof(wire), &dst),
              "CHAIN_ACK decode sched_ver=63");
        check(dst.sched_ver == PROTO_SCHED_VER_MAX,
              "CHAIN_ACK sched_ver=63 roundtrip");

        for (si = 0U; si < sizeof(bad_sver) / sizeof(bad_sver[0]); si++)
        {
            src.flow_ctrl = PROTO_FLOW_OK;
            src.sched_ver = bad_sver[si];
            memcpy(wire, buf_sentinel, sizeof(wire));
            check(proto_encode_chain_ack(&src, wire, sizeof(wire)) == 0U,
                  "CHAIN_ACK encode rejects sched_ver > 63");
            check(memcmp(wire, buf_sentinel, sizeof(wire)) == 0,
                  "CHAIN_ACK buf unchanged on bad sched_ver");

            src.sched_ver = 0x12U;
            check(proto_encode_chain_ack(&src, bad, sizeof(bad)) ==
                  PROTO_CHAIN_ACK_LEN, "CHAIN_ACK encode valid base");
            bad[2] = bad_sver[si];
            dst = sentinel;
            check(!proto_decode_chain_ack(bad, sizeof(bad), &dst),
                  "CHAIN_ACK decode rejects sched_ver > 63");
            check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
                  "CHAIN_ACK sentinel unchanged on bad sched_ver");
        }
        check(proto_encode_chain_ack(&src, wire, sizeof(wire)) ==
              PROTO_CHAIN_ACK_LEN, "CHAIN_ACK re-encode valid wire");
    }

    memcpy(bad, wire, sizeof(bad));
    bad[0] = (uint8_t)(PROTO_FRAME_AGG_DATA << PROTO_FRAME_TYPE_SHIFT);
    dst = sentinel;
    check(!proto_decode_chain_ack(bad, sizeof(bad), &dst),
          "CHAIN_ACK rejects wrong frame type");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "CHAIN_ACK sentinel unchanged on wrong type");

    src.flow_ctrl = PROTO_FLOW_OK;
    check(proto_encode_chain_ack(NULL, wire, sizeof(wire)) == 0U,
          "CHAIN_ACK encode rejects NULL frame");
    check(proto_encode_chain_ack(&src, NULL, sizeof(wire)) == 0U,
          "CHAIN_ACK encode rejects NULL buf");
    check(proto_encode_chain_ack(&src, wire, PROTO_CHAIN_ACK_LEN - 1U) == 0U,
          "CHAIN_ACK encode rejects short buf");

    dst = sentinel;
    check(!proto_decode_chain_ack(NULL, PROTO_CHAIN_ACK_LEN, &dst),
          "CHAIN_ACK decode rejects NULL buf");
    check(!proto_decode_chain_ack(wire, PROTO_CHAIN_ACK_LEN, NULL),
          "CHAIN_ACK decode rejects NULL frame");
    check(!proto_decode_chain_ack(wire, PROTO_CHAIN_ACK_LEN - 1U, &dst),
          "CHAIN_ACK decode rejects len=5");
    check(!proto_decode_chain_ack(wire, PROTO_CHAIN_ACK_LEN + 1U, &dst),
          "CHAIN_ACK decode rejects len=7");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "CHAIN_ACK sentinel unchanged on bad args");
}

static void test_keepalive_probe_codec(void)
{
    static const proto_probe_subtype_t subtypes[] =
    {
        PROTO_PROBE_KEEPALIVE_SYNC,
        PROTO_PROBE_LINK_PROBE,
        PROTO_PROBE_SYNC_VERIFY
    };
    static const int8_t val_cases[] = { -128, -124, -85, -1, 0, 127 };
    proto_keepalive_probe_t src;
    proto_keepalive_probe_t dst;
    proto_keepalive_probe_t sentinel;
    uint8_t wire[PROTO_KEEPALIVE_PROBE_LEN];
    uint8_t bad[PROTO_KEEPALIVE_PROBE_LEN];
    size_t si;
    uint8_t reply;
    size_t vi;
    uint8_t invalid_sub;

    memset(&sentinel, 0xA5, sizeof(sentinel));

    for (si = 0U; si < sizeof(subtypes) / sizeof(subtypes[0]); si++)
    {
        for (reply = 0U; reply < 2U; reply++)
        {
            for (vi = 0U; vi < sizeof(val_cases) / sizeof(val_cases[0]); vi++)
            {
                src.subtype = subtypes[si];
                src.is_reply = (reply != 0U);
                src.hop_dst = 0x0102U;
                src.hop_src = 0x0304U;
                src.probe_seq = (uint8_t)(0x80U + si);
                src.level_or_rssi = val_cases[vi];

                check(proto_encode_keepalive_probe(&src, wire, sizeof(wire)) ==
                      PROTO_KEEPALIVE_PROBE_LEN,
                      "encode KEEPALIVE_PROBE len 7");
                memset(&dst, 0xFF, sizeof(dst));
                check(proto_decode_keepalive_probe(wire, sizeof(wire), &dst),
                      "decode KEEPALIVE_PROBE valid");
                check(dst.subtype == src.subtype, "PROBE subtype");
                check(dst.is_reply == src.is_reply, "PROBE is_reply");
                check(dst.hop_dst == src.hop_dst, "PROBE hop_dst");
                check(dst.hop_src == src.hop_src, "PROBE hop_src");
                check(dst.probe_seq == src.probe_seq, "PROBE probe_seq");
                check(dst.level_or_rssi == val_cases[vi],
                      "PROBE level_or_rssi");
            }
        }
    }

    /* 精确校验编码布局（type=7, subtype=2, reply=1 -> 0xE9）。 */
    src.subtype = PROTO_PROBE_SYNC_VERIFY;
    src.is_reply = true;
    src.hop_dst = 0x0022U;
    src.hop_src = 0x0011U;
    src.probe_seq = 0x09U;
    src.level_or_rssi = -85;
    check(proto_encode_keepalive_probe(&src, wire, sizeof(wire)) ==
          PROTO_KEEPALIVE_PROBE_LEN, "encode KEEPALIVE_PROBE wire vector");
    check((wire[0] == 0xE9U) && (wire[1] == 0x22U) && (wire[2] == 0x00U) &&
          (wire[3] == 0x11U) && (wire[4] == 0x00U) && (wire[5] == 0x09U) &&
          (wire[6] == 0xABU), "KEEPALIVE_PROBE wire bytes match spec");

    /* 拒绝非法子类型 3..7（编码与解码）。 */
    for (invalid_sub = 3U; invalid_sub <= 7U; invalid_sub++)
    {
        src.subtype = (proto_probe_subtype_t)invalid_sub;
        check(proto_encode_keepalive_probe(&src, wire, sizeof(wire)) == 0U,
              "PROBE encode rejects subtype 3..7");

        memcpy(bad, wire, sizeof(bad));
        bad[0] = (uint8_t)((PROTO_FRAME_KEEPALIVE_PROBE <<
                            PROTO_FRAME_TYPE_SHIFT) |
                           (invalid_sub << PROTO_PROBE_SUBTYPE_SHIFT));
        dst = sentinel;
        check(!proto_decode_keepalive_probe(bad, sizeof(bad), &dst),
              "PROBE decode rejects subtype 3..7");
        check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
              "PROBE sentinel unchanged on invalid subtype");
    }

    /* 拒绝保留位 [1] 非零（0x02）。 */
    memcpy(bad, wire, sizeof(bad));
    bad[0] |= PROTO_PROBE_RSV_MASK;
    dst = sentinel;
    check(!proto_decode_keepalive_probe(bad, sizeof(bad), &dst),
          "PROBE rejects reserved bit 0x02");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "PROBE sentinel unchanged on reserved bit");

    /* 拒绝错误帧类型、短缓冲区、错误长度及 NULL。 */
    memcpy(bad, wire, sizeof(bad));
    bad[0] = (uint8_t)(PROTO_FRAME_CHAIN_ACK << PROTO_FRAME_TYPE_SHIFT);
    dst = sentinel;
    check(!proto_decode_keepalive_probe(bad, sizeof(bad), &dst),
          "PROBE rejects wrong frame type");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "PROBE sentinel unchanged on wrong type");

    src.subtype = PROTO_PROBE_KEEPALIVE_SYNC;
    check(proto_encode_keepalive_probe(NULL, wire, sizeof(wire)) == 0U,
          "PROBE encode rejects NULL frame");
    check(proto_encode_keepalive_probe(&src, NULL, sizeof(wire)) == 0U,
          "PROBE encode rejects NULL buf");
    check(proto_encode_keepalive_probe(&src, wire,
                                       PROTO_KEEPALIVE_PROBE_LEN - 1U) == 0U,
          "PROBE encode rejects short buf");

    dst = sentinel;
    check(!proto_decode_keepalive_probe(NULL, PROTO_KEEPALIVE_PROBE_LEN, &dst),
          "PROBE decode rejects NULL buf");
    check(!proto_decode_keepalive_probe(wire, PROTO_KEEPALIVE_PROBE_LEN, NULL),
          "PROBE decode rejects NULL frame");
    check(!proto_decode_keepalive_probe(wire,
                                        PROTO_KEEPALIVE_PROBE_LEN - 1U, &dst),
          "PROBE decode rejects len=6");
    check(!proto_decode_keepalive_probe(wire,
                                        PROTO_KEEPALIVE_PROBE_LEN + 1U, &dst),
          "PROBE decode rejects len=8");
    check(memcmp(&dst, &sentinel, sizeof(sentinel)) == 0,
          "PROBE sentinel unchanged on bad args");
}

int main(void)
{
    test_crc16_ccitt();
    test_crc32_ieee();
    test_clamp_phase_err_ticks();
    test_peek_frame_type();
    test_le_helpers();
    test_seq12_age4();
    test_record_codec();
    test_record_advance_age();
    test_s_data_codec();
    test_s_ack_codec();
    test_area_bcn_codec();
    test_join_req_codec();
    test_join_rsp_codec();
    test_local_schedule_math();
    test_agg_data_codec();
    test_chain_ack_codec();
    test_keepalive_probe_codec();

    printf("proto_v3_test: PASS\n");
    return EXIT_SUCCESS;
}
