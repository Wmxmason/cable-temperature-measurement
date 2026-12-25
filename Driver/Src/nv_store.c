#include <stddef.h>

#include <ti/drivers/NVS.h>

#include "Board.h"
#include "nv_store.h"
#include "proto_v3.h"
#include "time_wrap.h"

#define NV_STORE_SECTOR_A_OFFSET 0U                                            /* A 扇区偏移（字节） */
#define NV_STORE_ERASED_BYTE     0xFFU                                         /* Flash 擦除态字节值 */
#define NV_STORE_CRC_LEN         22U                                           /* CRC-16 覆盖字节数 */

/* 24 字节小端序线格式字段偏移定义。 */
#define NV_OFF_MAGIC             0U                                            /* [0..3] 魔数 */
#define NV_OFF_VERSION           4U                                            /* [4..5] 版本号 */
#define NV_OFF_RESERVED          6U                                            /* [6..7] 保留字段（0） */
#define NV_OFF_GENERATION        8U                                            /* [8..11] 递增代次（>=1） */
#define NV_OFF_SENSOR_ID         12U                                           /* [12..13] 传感器编号 */
#define NV_OFF_AREA_ID           14U                                           /* [14..15] 区域中继编号 */
#define NV_OFF_SLOT_ID           16U                                           /* [16] 区内槽位号 */
#define NV_OFF_SF_NOM            17U                                           /* [17] 标称超帧编号 */
#define NV_OFF_LOCAL_CH          18U                                           /* [18] 区内射频信道 */
#define NV_OFF_SCHED_VER         19U                                           /* [19] 排程版本号 */
#define NV_OFF_FLAGS             20U                                           /* [20..21] 标志位（0） */
#define NV_OFF_CRC16             22U                                           /* [22..23] CRC-16/CCITT */

typedef struct
{
    bool has_valid;                                                            /* 是否存在至少一条有效记录 */
    uint8_t active_sector;                                                     /* 活跃扇区：0=A，1=B */
    uint32_t active_gen;                                                       /* 活跃记录代次 */
    nv_store_binding_t active_binding;                                         /* 活跃绑定内容 */
    bool both_erased;                                                          /* 双扇区记录区是否均为 0xFF */
} nv_store_scan_t;

static NVS_Handle s_nvs_handle;
static size_t s_sector_size;
static bool s_initialized;

static bool nv_store_binding_valid(const nv_store_binding_t *binding)
{
    if (binding == NULL)
    {
        return false;
    }

    if (binding->slot_id >= PROTO_MAX_SENSORS_PER_AREA)
    {
        return false;
    }

    if (binding->sf_nom != proto_local_sf_nom(binding->area_id,
                                              binding->slot_id))
    {
        return false;
    }

    if (binding->local_ch != proto_local_channel(binding->area_id))
    {
        return false;
    }

    if (binding->sched_ver > PROTO_SCHED_VER_MAX)
    {
        return false;
    }

    return true;
}

static bool nv_store_binding_equal(const nv_store_binding_t *a,
                                   const nv_store_binding_t *b)
{
    return (a->sensor_id == b->sensor_id) &&
           (a->area_id == b->area_id) &&
           (a->slot_id == b->slot_id) &&
           (a->sf_nom == b->sf_nom) &&
           (a->local_ch == b->local_ch) &&
           (a->sched_ver == b->sched_ver);
}

static bool nv_store_is_all_erased(const uint8_t buf[NV_STORE_RECORD_SIZE])
{
    size_t i;

    for (i = 0U; i < NV_STORE_RECORD_SIZE; i++)
    {
        if (buf[i] != NV_STORE_ERASED_BYTE)
        {
            return false;
        }
    }

    return true;
}

static void nv_store_encode_record(uint32_t generation,
                                   const nv_store_binding_t *binding,
                                   uint8_t out[NV_STORE_RECORD_SIZE])
{
    uint16_t crc;

    proto_put_u32_le(&out[NV_OFF_MAGIC], NV_STORE_MAGIC);
    proto_put_u16_le(&out[NV_OFF_VERSION], NV_STORE_SCHEMA_VERSION);
    proto_put_u16_le(&out[NV_OFF_RESERVED], 0U);
    proto_put_u32_le(&out[NV_OFF_GENERATION], generation);
    proto_put_u16_le(&out[NV_OFF_SENSOR_ID], binding->sensor_id);
    proto_put_u16_le(&out[NV_OFF_AREA_ID], binding->area_id);
    out[NV_OFF_SLOT_ID] = binding->slot_id;
    out[NV_OFF_SF_NOM] = binding->sf_nom;
    out[NV_OFF_LOCAL_CH] = binding->local_ch;
    out[NV_OFF_SCHED_VER] = binding->sched_ver;
    proto_put_u16_le(&out[NV_OFF_FLAGS], 0U);

    crc = proto_crc16_ccitt(out, NV_STORE_CRC_LEN);
    proto_put_u16_le(&out[NV_OFF_CRC16], crc);
}

static bool nv_store_decode_record(const uint8_t raw[NV_STORE_RECORD_SIZE],
                                   uint32_t *generation_out,
                                   nv_store_binding_t *binding_out)
{
    uint32_t magic;
    uint16_t version;
    uint16_t reserved;
    uint32_t generation;
    uint16_t flags;
    uint16_t stored_crc;
    uint16_t calc_crc;
    nv_store_binding_t binding;

    magic = proto_get_u32_le(&raw[NV_OFF_MAGIC]);
    version = proto_get_u16_le(&raw[NV_OFF_VERSION]);
    reserved = proto_get_u16_le(&raw[NV_OFF_RESERVED]);
    generation = proto_get_u32_le(&raw[NV_OFF_GENERATION]);
    flags = proto_get_u16_le(&raw[NV_OFF_FLAGS]);
    stored_crc = proto_get_u16_le(&raw[NV_OFF_CRC16]);

    if (magic != NV_STORE_MAGIC ||
        version != NV_STORE_SCHEMA_VERSION ||
        reserved != 0U ||
        flags != 0U ||
        generation == 0U)
    {
        return false;
    }

    calc_crc = proto_crc16_ccitt(raw, NV_STORE_CRC_LEN);
    if (calc_crc != stored_crc)
    {
        return false;
    }

    binding.sensor_id = proto_get_u16_le(&raw[NV_OFF_SENSOR_ID]);
    binding.area_id = proto_get_u16_le(&raw[NV_OFF_AREA_ID]);
    binding.slot_id = raw[NV_OFF_SLOT_ID];
    binding.sf_nom = raw[NV_OFF_SF_NOM];
    binding.local_ch = raw[NV_OFF_LOCAL_CH];
    binding.sched_ver = raw[NV_OFF_SCHED_VER];

    if (!nv_store_binding_valid(&binding))
    {
        return false;
    }

    *generation_out = generation;
    *binding_out = binding;
    return true;
}

static nv_store_status_t nv_store_scan(nv_store_scan_t *scan)
{
    uint8_t raw_a[NV_STORE_RECORD_SIZE];
    uint8_t raw_b[NV_STORE_RECORD_SIZE];
    uint32_t gen_a = 0U;
    uint32_t gen_b = 0U;
    nv_store_binding_t bind_a;
    nv_store_binding_t bind_b;
    bool valid_a;
    bool valid_b;

    if (NVS_read(s_nvs_handle,
                 NV_STORE_SECTOR_A_OFFSET,
                 raw_a,
                 NV_STORE_RECORD_SIZE) != NVS_STATUS_SUCCESS)
    {
        return NV_STORE_ERR_IO;
    }

    if (NVS_read(s_nvs_handle,
                 s_sector_size,
                 raw_b,
                 NV_STORE_RECORD_SIZE) != NVS_STATUS_SUCCESS)
    {
        return NV_STORE_ERR_IO;
    }

    valid_a = nv_store_decode_record(raw_a, &gen_a, &bind_a);
    valid_b = nv_store_decode_record(raw_b, &gen_b, &bind_b);

    scan->has_valid = false;
    scan->active_sector = 0U;
    scan->active_gen = 0U;
    scan->both_erased = false;

    if (valid_a && valid_b)
    {
        scan->has_valid = true;
        /* 使用回绕安全差值比较代次，兼容 0xFFFFFFFF -> 1 跨零演进。 */
        if (TIME_DIFF(gen_b, gen_a) > 0)
        {
            scan->active_sector = 1U;
            scan->active_gen = gen_b;
            scan->active_binding = bind_b;
        }
        else
        {
            scan->active_sector = 0U;
            scan->active_gen = gen_a;
            scan->active_binding = bind_a;
        }
    }
    else if (valid_a)
    {
        scan->has_valid = true;
        scan->active_sector = 0U;
        scan->active_gen = gen_a;
        scan->active_binding = bind_a;
    }
    else if (valid_b)
    {
        scan->has_valid = true;
        scan->active_sector = 1U;
        scan->active_gen = gen_b;
        scan->active_binding = bind_b;
    }
    else
    {
        scan->both_erased = nv_store_is_all_erased(raw_a) &&
                            nv_store_is_all_erased(raw_b);
    }

    return NV_STORE_OK;
}

bool nv_store_init(void)
{
    NVS_Handle handle;
    NVS_Attrs attrs;

    if (s_initialized)
    {
        return true;
    }

    NVS_init();
    handle = NVS_open(Board_NVSINTERNAL, NULL);
    if (handle == NULL)
    {
        return false;
    }

    attrs.regionBase = NULL;
    attrs.regionSize = 0U;
    attrs.sectorSize = 0U;
    NVS_getAttrs(handle, &attrs);

    /* 无溢出校验 sectorSize >= RECORD_SIZE 且 regionSize >= 2 * sectorSize。 */
    if (attrs.sectorSize < NV_STORE_RECORD_SIZE ||
        attrs.regionSize < attrs.sectorSize ||
        (attrs.regionSize - attrs.sectorSize) < attrs.sectorSize)
    {
        NVS_close(handle);
        return false;
    }

    s_nvs_handle = handle;
    s_sector_size = attrs.sectorSize;
    s_initialized = true;
    return true;
}

bool nv_store_is_initialized(void)
{
    return s_initialized;
}

nv_store_status_t nv_store_load(nv_store_binding_t *out)
{
    nv_store_scan_t scan;
    nv_store_status_t status;

    if (out == NULL)
    {
        return NV_STORE_ERR_PARAM;
    }

    if (!s_initialized)
    {
        return NV_STORE_ERR_INIT;
    }

    status = nv_store_scan(&scan);
    if (status != NV_STORE_OK)
    {
        return status;
    }

    if (scan.has_valid)
    {
        *out = scan.active_binding;
        return NV_STORE_OK;
    }

    if (scan.both_erased)
    {
        return NV_STORE_EMPTY;
    }

    return NV_STORE_ERR_CORRUPT;
}

nv_store_status_t nv_store_save(const nv_store_binding_t *in)
{
    nv_store_scan_t scan;
    nv_store_status_t status;
    uint8_t raw[NV_STORE_RECORD_SIZE];
    size_t target_offset;
    uint32_t next_gen;

    if (!nv_store_binding_valid(in))
    {
        return NV_STORE_ERR_PARAM;
    }

    if (!s_initialized)
    {
        return NV_STORE_ERR_INIT;
    }

    status = nv_store_scan(&scan);
    if (status != NV_STORE_OK)
    {
        return status;
    }

    if (scan.has_valid && nv_store_binding_equal(&scan.active_binding, in))
    {
        return NV_STORE_OK;
    }

    if (scan.has_valid)
    {
        target_offset = (scan.active_sector == 0U) ?
                        s_sector_size : NV_STORE_SECTOR_A_OFFSET;
        next_gen = scan.active_gen + 1U;
        if (next_gen == 0U)
        {
            next_gen = 1U;
        }
    }
    else
    {
        target_offset = NV_STORE_SECTOR_A_OFFSET;
        next_gen = 1U;
    }

    nv_store_encode_record(next_gen, in, raw);

    if (NVS_write(s_nvs_handle,
                  target_offset,
                  raw,
                  NV_STORE_RECORD_SIZE,
                  NVS_WRITE_ERASE | NVS_WRITE_POST_VERIFY) !=
        NVS_STATUS_SUCCESS)
    {
        return NV_STORE_ERR_IO;
    }

    return NV_STORE_OK;
}

nv_store_status_t nv_store_erase(void)
{
    nv_store_scan_t scan;
    size_t first_offset;
    size_t second_offset;

    if (!s_initialized)
    {
        return NV_STORE_ERR_INIT;
    }

    /* 先擦除旧/非活跃扇区，避免双次擦除中途掉电导致旧代次绑定复活。 */
    if (nv_store_scan(&scan) == NV_STORE_OK &&
        scan.has_valid &&
        (scan.active_sector == 0U))
    {
        first_offset = s_sector_size;
        second_offset = NV_STORE_SECTOR_A_OFFSET;
    }
    else
    {
        first_offset = NV_STORE_SECTOR_A_OFFSET;
        second_offset = s_sector_size;
    }

    if (NVS_erase(s_nvs_handle,
                  first_offset,
                  s_sector_size) != NVS_STATUS_SUCCESS)
    {
        return NV_STORE_ERR_IO;
    }

    if (NVS_erase(s_nvs_handle,
                  second_offset,
                  s_sector_size) != NVS_STATUS_SUCCESS)
    {
        return NV_STORE_ERR_IO;
    }

    return NV_STORE_OK;
}
