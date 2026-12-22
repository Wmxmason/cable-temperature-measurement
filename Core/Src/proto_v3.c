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

uint16_t proto_pack_seq12_age4(uint16_t seq12, uint8_t age4)
{
    uint16_t seq_part = (uint16_t)((seq12 & PROTO_SEQ12_MASK) << 4U);
    uint16_t age_part = (uint16_t)(age4 & PROTO_AGE4_MASK);

    return (uint16_t)(seq_part | age_part);
}

void proto_unpack_seq12_age4(uint16_t packed, uint16_t *seq12, uint8_t *age4)
{
    if (seq12 != NULL)
    {
        *seq12 = (uint16_t)((packed >> 4U) & PROTO_SEQ12_MASK);
    }

    if (age4 != NULL)
    {
        *age4 = (uint8_t)(packed & PROTO_AGE4_MASK);
    }
}

bool proto_record_encode(const proto_record_t *rec,
                         uint8_t out[PROTO_RECORD_SIZE])
{
    uint16_t packed;

    if ((rec == NULL) || (out == NULL))
    {
        return false;
    }

    if ((rec->seq12 > PROTO_SEQ12_MAX) || (rec->age4 > PROTO_AGE4_MAX))
    {
        return false;
    }

    packed = proto_pack_seq12_age4(rec->seq12, rec->age4);
    proto_put_u16_le(&out[0], rec->area_id);
    proto_put_u16_le(&out[2], rec->sensor_id);
    proto_put_i16_le(&out[4], rec->temp_centi_c);
    proto_put_u16_le(&out[6], rec->hum_centi_pct);
    proto_put_u16_le(&out[8], packed);
    return true;
}

bool proto_record_decode(const uint8_t in[PROTO_RECORD_SIZE],
                         proto_record_t *rec)
{
    uint16_t packed;

    if ((in == NULL) || (rec == NULL))
    {
        return false;
    }

    rec->area_id = proto_get_u16_le(&in[0]);
    rec->sensor_id = proto_get_u16_le(&in[2]);
    rec->temp_centi_c = proto_get_i16_le(&in[4]);
    rec->hum_centi_pct = proto_get_u16_le(&in[6]);
    packed = proto_get_u16_le(&in[8]);
    proto_unpack_seq12_age4(packed, &rec->seq12, &rec->age4);
    return true;
}

bool proto_record_advance_age(proto_record_t *rec, uint32_t delta_sec)
{
    uint32_t added_steps;

    if (rec == NULL)
    {
        return false;
    }

    if (rec->age4 >= PROTO_AGE4_MAX)
    {
        rec->age4 = PROTO_AGE4_MAX;
        return false;
    }

    added_steps = delta_sec / PROTO_AGE_STEP_SEC;
    if (added_steps >= (uint32_t)(PROTO_AGE4_MAX - rec->age4))
    {
        rec->age4 = PROTO_AGE4_MAX;
        return false;
    }

    rec->age4 = (uint8_t)(rec->age4 + (uint8_t)added_steps);
    return true;
}

size_t proto_encode_s_data(const proto_s_data_t *frame,
                           uint8_t *buf,
                           size_t max_len)
{
    uint16_t crc;
    uint8_t ctrl;

    if ((frame == NULL) || (buf == NULL) || (max_len < PROTO_S_DATA_LEN))
    {
        return 0U;
    }

    if (frame->slot_id >= PROTO_MAX_SENSORS_PER_AREA)
    {
        return 0U;
    }

    if (!proto_record_encode(&frame->record, &buf[1]))
    {
        return 0U;
    }

    ctrl = (uint8_t)(((uint8_t)PROTO_FRAME_S_DATA << PROTO_FRAME_TYPE_SHIFT) |
                     ((frame->slot_id & PROTO_SLOT_ID_MASK) <<
                      PROTO_SLOT_ID_SHIFT) |
                     (frame->is_l2_retry ? PROTO_FLAG_BIT0_MASK : 0U));
    buf[0] = ctrl;
    crc = proto_crc16_ccitt(&buf[1], PROTO_RECORD_SIZE);
    proto_put_u16_le(&buf[11], crc);
    return PROTO_S_DATA_LEN;
}

bool proto_decode_s_data(const uint8_t *buf,
                         size_t len,
                         proto_s_data_t *frame)
{
    proto_frame_type_t ftype;
    uint8_t slot_id;
    uint16_t calc_crc;
    uint16_t wire_crc;
    proto_record_t tmp_rec;

    if ((buf == NULL) || (frame == NULL) || (len != PROTO_S_DATA_LEN))
    {
        return false;
    }

    if (!proto_peek_frame_type(buf, len, &ftype) ||
        (ftype != PROTO_FRAME_S_DATA))
    {
        return false;
    }

    slot_id = (uint8_t)((buf[0] >> PROTO_SLOT_ID_SHIFT) & PROTO_SLOT_ID_MASK);
    if (slot_id >= PROTO_MAX_SENSORS_PER_AREA)
    {
        return false;
    }

    calc_crc = proto_crc16_ccitt(&buf[1], PROTO_RECORD_SIZE);
    wire_crc = proto_get_u16_le(&buf[11]);
    if (calc_crc != wire_crc)
    {
        return false;
    }

    if (!proto_record_decode(&buf[1], &tmp_rec))
    {
        return false;
    }

    frame->slot_id = slot_id;
    frame->is_l2_retry = ((buf[0] & PROTO_FLAG_BIT0_MASK) != 0U);
    frame->record = tmp_rec;
    return true;
}

size_t proto_encode_s_ack(const proto_s_ack_t *frame,
                          uint8_t *buf,
                          size_t max_len)
{
    uint8_t ctrl;

    if ((frame == NULL) || (buf == NULL) || (max_len < PROTO_S_ACK_LEN))
    {
        return 0U;
    }

    if (frame->slot_id >= PROTO_MAX_SENSORS_PER_AREA)
    {
        return 0U;
    }

    ctrl = (uint8_t)(((uint8_t)PROTO_FRAME_S_ACK << PROTO_FRAME_TYPE_SHIFT) |
                     ((frame->slot_id & PROTO_SLOT_ID_MASK) <<
                      PROTO_SLOT_ID_SHIFT) |
                     (frame->rejoin_req ? PROTO_FLAG_BIT0_MASK : 0U));
    buf[0] = ctrl;
    buf[1] = frame->echo_seq_low;
    buf[2] = frame->assigned_subslot;
    proto_put_i16_le(&buf[3], frame->phase_err_ticks);
    return PROTO_S_ACK_LEN;
}

bool proto_decode_s_ack(const uint8_t *buf, size_t len, proto_s_ack_t *frame)
{
    proto_frame_type_t ftype;
    uint8_t slot_id;

    if ((buf == NULL) || (frame == NULL) || (len != PROTO_S_ACK_LEN))
    {
        return false;
    }

    if (!proto_peek_frame_type(buf, len, &ftype) ||
        (ftype != PROTO_FRAME_S_ACK))
    {
        return false;
    }

    slot_id = (uint8_t)((buf[0] >> PROTO_SLOT_ID_SHIFT) & PROTO_SLOT_ID_MASK);
    if (slot_id >= PROTO_MAX_SENSORS_PER_AREA)
    {
        return false;
    }

    frame->slot_id = slot_id;
    frame->rejoin_req = ((buf[0] & PROTO_FLAG_BIT0_MASK) != 0U);
    frame->echo_seq_low = buf[1];
    frame->assigned_subslot = buf[2];
    frame->phase_err_ticks = proto_get_i16_le(&buf[3]);
    return true;
}

size_t proto_encode_area_bcn(const proto_area_bcn_t *frame,
                             uint8_t *buf,
                             size_t max_len)
{
    uint8_t ctrl;

    if ((frame == NULL) || (buf == NULL) || (max_len < PROTO_AREA_BCN_LEN))
    {
        return 0U;
    }

    if ((frame->occupied_mask > PROTO_OCCUPIED_MASK_ALL) ||
        (frame->sched_ver > PROTO_SCHED_VER_MAX))
    {
        return 0U;
    }

    ctrl = (uint8_t)(((uint8_t)PROTO_FRAME_AREA_BCN << PROTO_FRAME_TYPE_SHIFT) |
                     (frame->join_permit ? PROTO_FLAG_BIT0_MASK : 0U));
    buf[0] = ctrl;
    proto_put_u16_le(&buf[1], frame->area_id);
    proto_put_u16_le(&buf[3], frame->sf_idx_epoch);
    proto_put_u16_le(&buf[5], frame->occupied_mask);
    buf[7] = frame->sched_ver;
    buf[8] = frame->free_l2_offset;
    proto_put_u16_le(&buf[9], frame->rtc_stamp);
    return PROTO_AREA_BCN_LEN;
}

bool proto_decode_area_bcn(const uint8_t *buf,
                           size_t len,
                           proto_area_bcn_t *frame)
{
    proto_frame_type_t ftype;
    uint8_t reserved;
    uint16_t occupied_mask;

    if ((buf == NULL) || (frame == NULL) || (len != PROTO_AREA_BCN_LEN))
    {
        return false;
    }

    if (!proto_peek_frame_type(buf, len, &ftype) ||
        (ftype != PROTO_FRAME_AREA_BCN))
    {
        return false;
    }

    reserved = (uint8_t)((buf[0] >> PROTO_SLOT_ID_SHIFT) & PROTO_SLOT_ID_MASK);
    if (reserved != 0U)
    {
        return false;
    }

    occupied_mask = proto_get_u16_le(&buf[5]);
    if ((occupied_mask > PROTO_OCCUPIED_MASK_ALL) ||
        (buf[7] > PROTO_SCHED_VER_MAX))
    {
        return false;
    }

    frame->join_permit = ((buf[0] & PROTO_FLAG_BIT0_MASK) != 0U);
    frame->area_id = proto_get_u16_le(&buf[1]);
    frame->sf_idx_epoch = proto_get_u16_le(&buf[3]);
    frame->occupied_mask = occupied_mask;
    frame->sched_ver = buf[7];
    frame->free_l2_offset = buf[8];
    frame->rtc_stamp = proto_get_u16_le(&buf[9]);
    return true;
}

size_t proto_encode_join_req(const proto_join_req_t *frame,
                             uint8_t *buf,
                             size_t max_len)
{
    uint8_t ctrl;

    if ((frame == NULL) || (buf == NULL) || (max_len < PROTO_JOIN_REQ_LEN))
    {
        return 0U;
    }

    ctrl = (uint8_t)(((uint8_t)PROTO_FRAME_JOIN_REQ << PROTO_FRAME_TYPE_SHIFT) |
                     (frame->is_rejoin ? PROTO_FLAG_BIT0_MASK : 0U));
    buf[0] = ctrl;
    proto_put_u16_le(&buf[1], frame->target_area_id);
    proto_put_u16_le(&buf[3], frame->sensor_id);
    return PROTO_JOIN_REQ_LEN;
}

bool proto_decode_join_req(const uint8_t *buf,
                           size_t len,
                           proto_join_req_t *frame)
{
    proto_frame_type_t ftype;
    uint8_t reserved;

    if ((buf == NULL) || (frame == NULL) || (len != PROTO_JOIN_REQ_LEN))
    {
        return false;
    }

    if (!proto_peek_frame_type(buf, len, &ftype) ||
        (ftype != PROTO_FRAME_JOIN_REQ))
    {
        return false;
    }

    reserved = (uint8_t)((buf[0] >> PROTO_SLOT_ID_SHIFT) & PROTO_SLOT_ID_MASK);
    if (reserved != 0U)
    {
        return false;
    }

    frame->is_rejoin = ((buf[0] & PROTO_FLAG_BIT0_MASK) != 0U);
    frame->target_area_id = proto_get_u16_le(&buf[1]);
    frame->sensor_id = proto_get_u16_le(&buf[3]);
    return true;
}

size_t proto_encode_join_rsp(const proto_join_rsp_t *frame,
                             uint8_t *buf,
                             size_t max_len)
{
    uint8_t ctrl;

    if ((frame == NULL) || (buf == NULL) || (max_len < PROTO_JOIN_RSP_LEN))
    {
        return 0U;
    }

    if (frame->accepted)
    {
        if ((frame->slot_id >= PROTO_MAX_SENSORS_PER_AREA) ||
            (frame->sf_nom >= PROTO_SUPERFRAMES_PER_CYCLE) ||
            (frame->local_ch >= PROTO_CHANNEL_COUNT))
        {
            return 0U;
        }
    }
    else if (frame->slot_id > PROTO_SLOT_ID_MASK)
    {
        return 0U;
    }

    ctrl = (uint8_t)(((uint8_t)PROTO_FRAME_JOIN_RSP << PROTO_FRAME_TYPE_SHIFT) |
                     ((frame->slot_id & PROTO_SLOT_ID_MASK) <<
                      PROTO_SLOT_ID_SHIFT) |
                     (frame->accepted ? PROTO_FLAG_BIT0_MASK : 0U));
    buf[0] = ctrl;
    proto_put_u16_le(&buf[1], frame->area_id);
    proto_put_u16_le(&buf[3], frame->sensor_id);
    buf[5] = frame->sf_nom;
    buf[6] = frame->local_ch;
    proto_put_i16_le(&buf[7], frame->phase_err_ticks);
    return PROTO_JOIN_RSP_LEN;
}

bool proto_decode_join_rsp(const uint8_t *buf,
                           size_t len,
                           proto_join_rsp_t *frame)
{
    proto_frame_type_t ftype;
    uint8_t slot_id;
    bool accepted;
    uint8_t sf_nom;
    uint8_t local_ch;

    if ((buf == NULL) || (frame == NULL) || (len != PROTO_JOIN_RSP_LEN))
    {
        return false;
    }

    if (!proto_peek_frame_type(buf, len, &ftype) ||
        (ftype != PROTO_FRAME_JOIN_RSP))
    {
        return false;
    }

    slot_id = (uint8_t)((buf[0] >> PROTO_SLOT_ID_SHIFT) & PROTO_SLOT_ID_MASK);
    accepted = ((buf[0] & PROTO_FLAG_BIT0_MASK) != 0U);
    sf_nom = buf[5];
    local_ch = buf[6];

    if (accepted)
    {
        if ((slot_id >= PROTO_MAX_SENSORS_PER_AREA) ||
            (sf_nom >= PROTO_SUPERFRAMES_PER_CYCLE) ||
            (local_ch >= PROTO_CHANNEL_COUNT))
        {
            return false;
        }
    }

    frame->slot_id = slot_id;
    frame->accepted = accepted;
    frame->area_id = proto_get_u16_le(&buf[1]);
    frame->sensor_id = proto_get_u16_le(&buf[3]);
    frame->sf_nom = sf_nom;
    frame->local_ch = local_ch;
    frame->phase_err_ticks = proto_get_i16_le(&buf[7]);
    return true;
}

uint8_t proto_local_channel(uint16_t area_id)
{
    return (uint8_t)(area_id % PROTO_CHANNEL_COUNT);
}

uint8_t proto_local_sf_nom(uint16_t area_id, uint8_t slot_id)
{
    uint32_t sf_nom;

    if (slot_id >= PROTO_MAX_SENSORS_PER_AREA)
    {
        return PROTO_INVALID_SF;
    }

    sf_nom = ((3U * (uint32_t)slot_id) +
              ((uint32_t)area_id % PROTO_LOCAL_PHASE_COUNT)) %
             PROTO_SUPERFRAMES_PER_CYCLE;
    return (uint8_t)sf_nom;
}

uint8_t proto_local_l2_retry_sf(uint16_t area_id,
                                uint8_t slot_id,
                                uint8_t attempt)
{
    uint8_t sf_nom;

    if ((attempt == 0U) || (attempt > PROTO_L2_MAX_ATTEMPTS))
    {
        return PROTO_INVALID_SF;
    }

    sf_nom = proto_local_sf_nom(area_id, slot_id);
    if (sf_nom == PROTO_INVALID_SF)
    {
        return PROTO_INVALID_SF;
    }

    return (uint8_t)(((uint32_t)sf_nom + (uint32_t)attempt) %
                     PROTO_SUPERFRAMES_PER_CYCLE);
}

bool proto_is_wbyp_superframe(uint32_t sf_idx)
{
    return ((sf_idx % 3U) == 2U);
}

size_t proto_encode_agg_data(const proto_agg_data_t *frame,
                             uint8_t *buf,
                             size_t max_len)
{
    uint8_t max_records;
    size_t body_len;
    size_t total_len;
    uint8_t i;
    uint32_t crc;

    if ((frame == NULL) || (buf == NULL))
    {
        return 0U;
    }

    if (frame->sched_ver > PROTO_SCHED_VER_MAX)
    {
        return 0U;
    }

    if (frame->is_lrm && frame->rate_200k)
    {
        return 0U;
    }

    max_records = frame->is_lrm ? PROTO_AGG_MAX_RECORDS_LRM :
                                  PROTO_AGG_MAX_RECORDS_50K;
    if ((frame->record_count == 0U) || (frame->record_count > max_records))
    {
        return 0U;
    }

    body_len = PROTO_AGG_HDR_LEN +
               ((size_t)frame->record_count * PROTO_RECORD_SIZE);
    total_len = body_len + PROTO_AGG_CRC32_LEN;
    if (max_len < total_len)
    {
        return 0U;
    }

    /* 写入 buf 前预校验全部记录，保证编码失败时 buf 字节零改动。 */
    for (i = 0U; i < frame->record_count; i++)
    {
        if ((frame->records[i].seq12 > PROTO_SEQ12_MAX) ||
            (frame->records[i].age4 > PROTO_AGE4_MAX))
        {
            return 0U;
        }
    }

    buf[0] = (uint8_t)(((uint8_t)PROTO_FRAME_AGG_DATA <<
                        PROTO_FRAME_TYPE_SHIFT) |
                       ((frame->record_count & PROTO_SLOT_ID_MASK) <<
                        PROTO_SLOT_ID_SHIFT) |
                       (frame->is_bypass ? PROTO_FLAG_BIT0_MASK : 0U));
    buf[1] = (uint8_t)(((frame->sched_ver & PROTO_SCHED_VER_MASK) <<
                        PROTO_SCHED_VER_SHIFT) |
                       (frame->is_lrm ? PROTO_AGG_FLAG_LRM_MASK : 0U) |
                       (frame->rate_200k ? PROTO_AGG_FLAG_200K_MASK : 0U));
    proto_put_u16_le(&buf[2], frame->hop_dst);
    proto_put_u16_le(&buf[4], frame->hop_src);
    buf[6] = frame->batch_seq;

    for (i = 0U; i < frame->record_count; i++)
    {
        size_t offset = PROTO_AGG_HDR_LEN + ((size_t)i * PROTO_RECORD_SIZE);

        if (!proto_record_encode(&frame->records[i], &buf[offset]))
        {
            return 0U;
        }
    }

    crc = proto_crc32_ieee(buf, body_len);
    proto_put_u32_le(&buf[body_len], crc);
    return total_len;
}

bool proto_decode_agg_data(const uint8_t *buf,
                           size_t len,
                           proto_agg_data_t *frame)
{
    proto_frame_type_t ftype;
    uint8_t rec_count;
    bool is_lrm;
    bool rate_200k;
    uint8_t max_records;
    size_t body_len;
    size_t expected_len;
    uint32_t calc_crc;
    uint32_t wire_crc;
    proto_agg_data_t tmp;
    uint8_t i;

    if ((buf == NULL) || (frame == NULL))
    {
        return false;
    }

    if ((len < PROTO_AGG_MIN_LEN) || (len > PROTO_AGG_MAX_LEN_50K))
    {
        return false;
    }

    if (!proto_peek_frame_type(buf, len, &ftype) ||
        (ftype != PROTO_FRAME_AGG_DATA))
    {
        return false;
    }

    rec_count = (uint8_t)((buf[0] >> PROTO_SLOT_ID_SHIFT) & PROTO_SLOT_ID_MASK);
    is_lrm = ((buf[1] & PROTO_AGG_FLAG_LRM_MASK) != 0U);
    rate_200k = ((buf[1] & PROTO_AGG_FLAG_200K_MASK) != 0U);
    if (is_lrm && rate_200k)
    {
        return false;
    }

    max_records = is_lrm ? PROTO_AGG_MAX_RECORDS_LRM :
                           PROTO_AGG_MAX_RECORDS_50K;
    if ((rec_count == 0U) || (rec_count > max_records))
    {
        return false;
    }

    body_len = PROTO_AGG_HDR_LEN + ((size_t)rec_count * PROTO_RECORD_SIZE);
    expected_len = body_len + PROTO_AGG_CRC32_LEN;
    if (len != expected_len)
    {
        return false;
    }

    calc_crc = proto_crc32_ieee(buf, body_len);
    wire_crc = proto_get_u32_le(&buf[body_len]);
    if (calc_crc != wire_crc)
    {
        return false;
    }

    tmp.is_bypass = ((buf[0] & PROTO_FLAG_BIT0_MASK) != 0U);
    tmp.is_lrm = is_lrm;
    tmp.rate_200k = rate_200k;
    tmp.sched_ver = (uint8_t)((buf[1] >> PROTO_SCHED_VER_SHIFT) &
                              PROTO_SCHED_VER_MASK);
    tmp.hop_dst = proto_get_u16_le(&buf[2]);
    tmp.hop_src = proto_get_u16_le(&buf[4]);
    tmp.batch_seq = buf[6];
    tmp.record_count = rec_count;

    for (i = 0U; i < rec_count; i++)
    {
        size_t offset = PROTO_AGG_HDR_LEN + ((size_t)i * PROTO_RECORD_SIZE);

        if (!proto_record_decode(&buf[offset], &tmp.records[i]))
        {
            return false;
        }
    }

    for (i = rec_count; i < PROTO_AGG_MAX_RECORDS_50K; i++)
    {
        tmp.records[i].area_id = 0U;
        tmp.records[i].sensor_id = 0U;
        tmp.records[i].temp_centi_c = 0;
        tmp.records[i].hum_centi_pct = 0U;
        tmp.records[i].seq12 = 0U;
        tmp.records[i].age4 = 0U;
    }

    *frame = tmp;
    return true;
}

size_t proto_encode_chain_ack(const proto_chain_ack_t *frame,
                              uint8_t *buf,
                              size_t max_len)
{
    uint8_t flow;
    uint8_t ctrl;

    if ((frame == NULL) || (buf == NULL) || (max_len < PROTO_CHAIN_ACK_LEN))
    {
        return 0U;
    }

    if ((unsigned int)frame->flow_ctrl > (unsigned int)PROTO_FLOW_BUSY_HOLD)
    {
        return 0U;
    }

    if (frame->sched_ver > PROTO_SCHED_VER_MAX)
    {
        return 0U;
    }

    flow = (uint8_t)((uint8_t)frame->flow_ctrl & PROTO_FLOW_CTRL_MASK);
    ctrl = (uint8_t)(((uint8_t)PROTO_FRAME_CHAIN_ACK <<
                      PROTO_FRAME_TYPE_SHIFT) |
                     (flow << PROTO_FLOW_CTRL_SHIFT) |
                     (frame->is_bypass_ack ? PROTO_FLAG_BIT0_MASK : 0U));
    buf[0] = ctrl;
    buf[1] = frame->echo_batch_seq;
    buf[2] = frame->sched_ver;
    buf[3] = frame->sync_level;
    proto_put_i16_le(&buf[4], frame->phase_err_ticks);
    return PROTO_CHAIN_ACK_LEN;
}

bool proto_decode_chain_ack(const uint8_t *buf,
                            size_t len,
                            proto_chain_ack_t *frame)
{
    proto_frame_type_t ftype;
    uint8_t raw_flow;

    if ((buf == NULL) || (frame == NULL) || (len != PROTO_CHAIN_ACK_LEN))
    {
        return false;
    }

    if (!proto_peek_frame_type(buf, len, &ftype) ||
        (ftype != PROTO_FRAME_CHAIN_ACK))
    {
        return false;
    }

    if ((buf[0] & PROTO_CHAIN_ACK_RSV_MASK) != 0U)
    {
        return false;
    }

    raw_flow = (uint8_t)((buf[0] >> PROTO_FLOW_CTRL_SHIFT) &
                         PROTO_FLOW_CTRL_MASK);
    if (raw_flow > (uint8_t)PROTO_FLOW_BUSY_HOLD)
    {
        return false;
    }

    if (buf[2] > PROTO_SCHED_VER_MAX)
    {
        return false;
    }

    frame->flow_ctrl = (proto_flow_ctrl_t)raw_flow;
    frame->is_bypass_ack = ((buf[0] & PROTO_FLAG_BIT0_MASK) != 0U);
    frame->echo_batch_seq = buf[1];
    frame->sched_ver = buf[2];
    frame->sync_level = buf[3];
    frame->phase_err_ticks = proto_get_i16_le(&buf[4]);
    return true;
}

size_t proto_encode_keepalive_probe(const proto_keepalive_probe_t *frame,
                                    uint8_t *buf,
                                    size_t max_len)
{
    uint8_t sub;
    uint8_t ctrl;

    if ((frame == NULL) || (buf == NULL) ||
        (max_len < PROTO_KEEPALIVE_PROBE_LEN))
    {
        return 0U;
    }

    if ((unsigned int)frame->subtype > (unsigned int)PROTO_PROBE_SYNC_VERIFY)
    {
        return 0U;
    }

    sub = (uint8_t)((uint8_t)frame->subtype & PROTO_PROBE_SUBTYPE_MASK);
    ctrl = (uint8_t)(((uint8_t)PROTO_FRAME_KEEPALIVE_PROBE <<
                      PROTO_FRAME_TYPE_SHIFT) |
                     (sub << PROTO_PROBE_SUBTYPE_SHIFT) |
                     (frame->is_reply ? PROTO_FLAG_BIT0_MASK : 0U));
    buf[0] = ctrl;
    proto_put_u16_le(&buf[1], frame->hop_dst);
    proto_put_u16_le(&buf[3], frame->hop_src);
    buf[5] = frame->probe_seq;
    buf[6] = (uint8_t)frame->level_or_rssi;
    return PROTO_KEEPALIVE_PROBE_LEN;
}

bool proto_decode_keepalive_probe(const uint8_t *buf,
                                  size_t len,
                                  proto_keepalive_probe_t *frame)
{
    proto_frame_type_t ftype;
    uint8_t raw_sub;

    if ((buf == NULL) || (frame == NULL) || (len != PROTO_KEEPALIVE_PROBE_LEN))
    {
        return false;
    }

    if (!proto_peek_frame_type(buf, len, &ftype) ||
        (ftype != PROTO_FRAME_KEEPALIVE_PROBE))
    {
        return false;
    }

    if ((buf[0] & PROTO_PROBE_RSV_MASK) != 0U)
    {
        return false;
    }

    raw_sub = (uint8_t)((buf[0] >> PROTO_PROBE_SUBTYPE_SHIFT) &
                        PROTO_PROBE_SUBTYPE_MASK);
    if (raw_sub > (uint8_t)PROTO_PROBE_SYNC_VERIFY)
    {
        return false;
    }

    frame->subtype = (proto_probe_subtype_t)raw_sub;
    frame->is_reply = ((buf[0] & PROTO_FLAG_BIT0_MASK) != 0U);
    frame->hop_dst = proto_get_u16_le(&buf[1]);
    frame->hop_src = proto_get_u16_le(&buf[3]);
    frame->probe_seq = buf[5];
    if (buf[6] >= 0x80U)
    {
        frame->level_or_rssi = (int8_t)((int16_t)buf[6] - 256);
    }
    else
    {
        frame->level_or_rssi = (int8_t)buf[6];
    }

    return true;
}
