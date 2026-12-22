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

int main(void)
{
    test_crc16_ccitt();
    test_crc32_ieee();
    test_clamp_phase_err_ticks();
    test_peek_frame_type();
    test_le_helpers();

    printf("proto_v3_test: PASS\n");
    return EXIT_SUCCESS;
}
