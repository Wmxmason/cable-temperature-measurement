#include "proto_v3.h"

/*
 * CRC-32 IEEE 802.3 / 802.15.4g 反转半字节查找表（16 项 x 4 字节 = 64 字节 Flash）。
 * 对应反转多项式 0xEDB88320UL，兼顾 CC1310 Flash 占用与计算速度。
 */
static const uint32_t s_crc32_nibble_tbl[16] =
{
    0x00000000UL, 0x1DB71064UL, 0x3B6E20C8UL, 0x26D930ACUL,
    0x76DC4190UL, 0x6B6B51F4UL, 0x4DB26158UL, 0x5005713CUL,
    0xEDB88320UL, 0xF00F9344UL, 0xD6D6A3E8UL, 0xCB61B38CUL,
    0x9B64C2B0UL, 0x86D3D2D4UL, 0xA00AE278UL, 0xBDBDF21CUL
};

void proto_put_u16_le(uint8_t *dst, uint16_t val)
{
    if (dst == NULL)
    {
        return;
    }

    dst[0] = (uint8_t)(val & 0xFFU);
    dst[1] = (uint8_t)((val >> 8U) & 0xFFU);
}

uint16_t proto_get_u16_le(const uint8_t *src)
{
    if (src == NULL)
    {
        return 0U;
    }

    return (uint16_t)((uint16_t)src[0] | ((uint16_t)src[1] << 8U));
}

void proto_put_i16_le(uint8_t *dst, int16_t val)
{
    proto_put_u16_le(dst, (uint16_t)val);
}

int16_t proto_get_i16_le(const uint8_t *src)
{
    uint16_t raw;

    if (src == NULL)
    {
        return 0;
    }

    raw = proto_get_u16_le(src);
    if (raw >= 0x8000U)
    {
        return (int16_t)((int32_t)raw - (int32_t)0x10000);
    }

    return (int16_t)raw;
}

void proto_put_u32_le(uint8_t *dst, uint32_t val)
{
    if (dst == NULL)
    {
        return;
    }

    dst[0] = (uint8_t)(val & 0xFFUL);
    dst[1] = (uint8_t)((val >> 8U) & 0xFFUL);
    dst[2] = (uint8_t)((val >> 16U) & 0xFFUL);
    dst[3] = (uint8_t)((val >> 24U) & 0xFFUL);
}

uint32_t proto_get_u32_le(const uint8_t *src)
{
    if (src == NULL)
    {
        return 0UL;
    }

    return ((uint32_t)src[0]) |
           ((uint32_t)src[1] << 8U) |
           ((uint32_t)src[2] << 16U) |
           ((uint32_t)src[3] << 24U);
}

uint16_t proto_crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFU;
    size_t i;
    uint8_t bit;

    if ((data == NULL) || (len == 0U))
    {
        return 0xFFFFU;
    }

    for (i = 0U; i < len; i++)
    {
        crc ^= (uint16_t)((uint16_t)data[i] << 8U);
        for (bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 0x8000U) != 0U)
            {
                crc = (uint16_t)((uint16_t)(crc << 1U) ^ 0x1021U);
            }
            else
            {
                crc = (uint16_t)(crc << 1U);
            }
        }
    }

    return crc;
}

uint32_t proto_crc32_ieee(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFUL;
    size_t i;

    if ((data == NULL) || (len == 0U))
    {
        return 0x00000000UL;
    }

    for (i = 0U; i < len; i++)
    {
        uint32_t byte_val = (uint32_t)data[i];

        crc = (crc >> 4U) ^ s_crc32_nibble_tbl[(crc ^ byte_val) & 0x0FUL];
        crc = (crc >> 4U) ^
              s_crc32_nibble_tbl[(crc ^ (byte_val >> 4U)) & 0x0FUL];
    }

    return crc ^ 0xFFFFFFFFUL;
}

int16_t proto_clamp_phase_err_ticks(int32_t err_ticks)
{
    if (err_ticks > (int32_t)INT16_MAX)
    {
        return INT16_MAX;
    }
    if (err_ticks < (int32_t)INT16_MIN)
    {
        return INT16_MIN;
    }

    return (int16_t)err_ticks;
}

bool proto_peek_frame_type(const uint8_t *buf,
                           size_t len,
                           proto_frame_type_t *type)
{
    uint8_t raw_type;

    if ((buf == NULL) || (len == 0U) || (type == NULL))
    {
        return false;
    }

    raw_type = (uint8_t)((buf[0] >> PROTO_FRAME_TYPE_SHIFT) &
                         PROTO_FRAME_TYPE_MASK);
    *type = (proto_frame_type_t)raw_type;
    return true;
}
