#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "Board.h"
#include "nv_store.h"
#include "proto_v3.h"
#include <ti/drivers/NVS.h>

#define TEST_SECTOR_SIZE     4096U                                             /* 模拟 CC1310 扇区大小 */
#define TEST_REGION_SECTORS  4U                                                /* 与板级配置保持一致 */
#define TEST_REGION_SIZE     (TEST_SECTOR_SIZE * TEST_REGION_SECTORS)          /* 模拟 NVS 总容量 */
#define TEST_SENTINEL_ID     0xA55AU                                           /* 输出保护哨兵值 */

static struct NVS_Config_ s_nvs_cfg = {Board_NVSINTERNAL};
static uint8_t s_flash[TEST_REGION_SIZE];

static unsigned int s_init_count;
static unsigned int s_open_count;
static unsigned int s_close_count;
static unsigned int s_read_count;
static unsigned int s_write_count;
static unsigned int s_erase_count;
static size_t s_last_write_offset;
static size_t s_last_write_size;
static uint_fast16_t s_last_write_flags;
static size_t s_last_erase_offset;
static size_t s_last_erase_size;

static size_t s_mock_sector_size = TEST_SECTOR_SIZE;
static size_t s_mock_region_size = TEST_REGION_SIZE;
static bool s_fail_open;
static int s_fail_read_call;
static int s_read_call_idx;
static int_fast16_t s_write_status = NVS_STATUS_SUCCESS;
static int s_fail_erase_call;
static int s_erase_call_idx;

static void require(int condition, const char *message)
{
    if (!condition)
    {
        (void)fprintf(stderr, "nv_store_test FAIL: %s\n", message);
        exit(EXIT_FAILURE);
    }
}

static void reset_faults(void)
{
    s_fail_open = false;
    s_fail_read_call = 0;
    s_read_call_idx = 0;
    s_write_status = NVS_STATUS_SUCCESS;
    s_fail_erase_call = 0;
    s_erase_call_idx = 0;
}

static void reset_flash_erased(void)
{
    (void)memset(s_flash, 0xFF, sizeof(s_flash));
}

void NVS_init(void)
{
    s_init_count++;
}

void NVS_Params_init(NVS_Params *params)
{
    if (params != NULL)
    {
        params->custom = NULL;
    }
}

NVS_Handle NVS_open(uint_least8_t index, NVS_Params *params)
{
    require(index == Board_NVSINTERNAL, "NVS_open unexpected index");
    require(params == NULL, "NVS_open expected default NULL params");
    s_open_count++;
    if (s_fail_open)
    {
        return NULL;
    }
    return &s_nvs_cfg;
}

void NVS_close(NVS_Handle handle)
{
    require(handle == &s_nvs_cfg, "NVS_close unexpected handle");
    s_close_count++;
}

void NVS_getAttrs(NVS_Handle handle, NVS_Attrs *attrs)
{
    require(handle == &s_nvs_cfg, "NVS_getAttrs unexpected handle");
    require(attrs != NULL, "NVS_getAttrs NULL attrs");
    attrs->regionBase = s_flash;
    attrs->regionSize = s_mock_region_size;
    attrs->sectorSize = s_mock_sector_size;
}

int_fast16_t NVS_read(NVS_Handle handle,
                      size_t offset,
                      void *buffer,
                      size_t bufferSize)
{
    require(handle == &s_nvs_cfg, "NVS_read unexpected handle");
    require(buffer != NULL, "NVS_read NULL buffer");
    require(offset <= TEST_REGION_SIZE &&
            bufferSize <= (TEST_REGION_SIZE - offset),
            "NVS_read out of bounds");

    s_read_count++;
    s_read_call_idx++;
    if (s_fail_read_call != 0 && s_read_call_idx == s_fail_read_call)
    {
        return NVS_STATUS_ERROR;
    }

    (void)memcpy(buffer, &s_flash[offset], bufferSize);
    return NVS_STATUS_SUCCESS;
}

int_fast16_t NVS_write(NVS_Handle handle,
                       size_t offset,
                       void *buffer,
                       size_t bufferSize,
                       uint_fast16_t flags)
{
    size_t sector_base;

    require(handle == &s_nvs_cfg, "NVS_write unexpected handle");
    require(buffer != NULL, "NVS_write NULL buffer");
    require(offset <= TEST_REGION_SIZE &&
            bufferSize <= (TEST_REGION_SIZE - offset),
            "NVS_write out of bounds");

    s_write_count++;
    s_last_write_offset = offset;
    s_last_write_size = bufferSize;
    s_last_write_flags = flags;

    if (s_write_status != NVS_STATUS_SUCCESS)
    {
        return s_write_status;
    }

    if ((flags & NVS_WRITE_ERASE) != 0U)
    {
        require((offset % TEST_SECTOR_SIZE) == 0U,
                "NVS_write with ERASE must be sector-aligned");
        sector_base = offset;
        (void)memset(&s_flash[sector_base], 0xFF, TEST_SECTOR_SIZE);
        s_erase_count++;
    }

    (void)memcpy(&s_flash[offset], buffer, bufferSize);
    return NVS_STATUS_SUCCESS;
}

int_fast16_t NVS_erase(NVS_Handle handle, size_t offset, size_t size)
{
    require(handle == &s_nvs_cfg, "NVS_erase unexpected handle");
    require((offset % TEST_SECTOR_SIZE) == 0U,
            "NVS_erase offset must be sector-aligned");
    require((size % TEST_SECTOR_SIZE) == 0U,
            "NVS_erase size must be multiple of sector size");
    require(offset <= TEST_REGION_SIZE &&
            size <= (TEST_REGION_SIZE - offset),
            "NVS_erase out of bounds");

    s_erase_count++;
    s_erase_call_idx++;
    s_last_erase_offset = offset;
    s_last_erase_size = size;

    if (s_fail_erase_call != 0 && s_erase_call_idx == s_fail_erase_call)
    {
        return NVS_STATUS_ERROR;
    }

    (void)memset(&s_flash[offset], 0xFF, size);
    return NVS_STATUS_SUCCESS;
}

static nv_store_binding_t make_binding(uint16_t sensor_id,
                                       uint16_t area_id,
                                       uint8_t slot_id,
                                       uint8_t sched_ver)
{
    nv_store_binding_t b;

    b.sensor_id = sensor_id;
    b.area_id = area_id;
    b.slot_id = slot_id;
    b.sf_nom = proto_local_sf_nom(area_id, slot_id);
    b.local_ch = proto_local_channel(area_id);
    b.sched_ver = sched_ver;
    return b;
}

static bool binding_eq(const nv_store_binding_t *a, const nv_store_binding_t *b)
{
    return (a->sensor_id == b->sensor_id) &&
           (a->area_id == b->area_id) &&
           (a->slot_id == b->slot_id) &&
           (a->sf_nom == b->sf_nom) &&
           (a->local_ch == b->local_ch) &&
           (a->sched_ver == b->sched_ver);
}

static nv_store_binding_t make_sentinel(void)
{
    nv_store_binding_t s;

    s.sensor_id = TEST_SENTINEL_ID;
    s.area_id = 0x5AA5U;
    s.slot_id = 7U;
    s.sf_nom = 29U;
    s.local_ch = 3U;
    s.sched_ver = 63U;
    return s;
}

static void encode_raw_record(uint8_t out[NV_STORE_RECORD_SIZE],
                              uint32_t magic,
                              uint16_t version,
                              uint16_t reserved,
                              uint32_t generation,
                              const nv_store_binding_t *b,
                              uint16_t flags,
                              bool valid_crc)
{
    uint16_t crc;

    proto_put_u32_le(&out[0], magic);
    proto_put_u16_le(&out[4], version);
    proto_put_u16_le(&out[6], reserved);
    proto_put_u32_le(&out[8], generation);
    proto_put_u16_le(&out[12], b->sensor_id);
    proto_put_u16_le(&out[14], b->area_id);
    out[16] = b->slot_id;
    out[17] = b->sf_nom;
    out[18] = b->local_ch;
    out[19] = b->sched_ver;
    proto_put_u16_le(&out[20], flags);

    crc = proto_crc16_ccitt(out, 22U);
    if (!valid_crc)
    {
        crc ^= 0x0001U;
    }
    proto_put_u16_le(&out[22], crc);
}

static void write_sector_raw(uint8_t sector_idx,
                             const uint8_t raw[NV_STORE_RECORD_SIZE])
{
    size_t offset = (size_t)sector_idx * TEST_SECTOR_SIZE;

    (void)memset(&s_flash[offset], 0xFF, TEST_SECTOR_SIZE);
    (void)memcpy(&s_flash[offset], raw, NV_STORE_RECORD_SIZE);
}

static void test_pre_init_and_init_failures(void)
{
    nv_store_binding_t out = make_sentinel();
    nv_store_binding_t sentinel = out;
    nv_store_binding_t valid = make_binding(0x0102U, 0x0011U, 3U, 5U);
    nv_store_binding_t bad = valid;

    reset_flash_erased();
    reset_faults();

    /* 1. 未初始化前拦截与参数优先级检查。 */
    require(!nv_store_is_initialized(), "should not be initialized initially");
    require(nv_store_load(NULL) == NV_STORE_ERR_PARAM,
            "load(NULL) should return ERR_PARAM");
    require(nv_store_load(&out) == NV_STORE_ERR_INIT,
            "load before init should return ERR_INIT");
    require(binding_eq(&out, &sentinel), "load ERR_INIT modified *out");

    require(nv_store_save(NULL) == NV_STORE_ERR_PARAM,
            "save(NULL) should return ERR_PARAM");
    bad.slot_id = PROTO_MAX_SENSORS_PER_AREA;
    require(nv_store_save(&bad) == NV_STORE_ERR_PARAM,
            "save(invalid) before init should return ERR_PARAM");
    require(nv_store_save(&valid) == NV_STORE_ERR_INIT,
            "save before init should return ERR_INIT");
    require(nv_store_erase() == NV_STORE_ERR_INIT,
            "erase before init should return ERR_INIT");

    /* 2a. NVS_open 失败。 */
    s_fail_open = true;
    require(!nv_store_init(), "init should fail when NVS_open returns NULL");
    require(!nv_store_is_initialized(), "is_initialized must stay false");
    require(s_close_count == 0U, "must not close NULL handle");
    reset_faults();

    /* 2b. sectorSize 小于记录长度。 */
    s_mock_sector_size = NV_STORE_RECORD_SIZE - 1U;
    s_mock_region_size = TEST_REGION_SIZE;
    require(!nv_store_init(), "init should reject too-small sectorSize");
    require(s_close_count == 1U, "must close handle on sectorSize failure");

    /* 2c. regionSize 仅 1 个扇区。 */
    s_mock_sector_size = TEST_SECTOR_SIZE;
    s_mock_region_size = TEST_SECTOR_SIZE;
    require(!nv_store_init(), "init should reject single-sector region");
    require(s_close_count == 2U, "must close handle on single-sector failure");

    /* 2d. regionSize 差 1 字节不足 2 个扇区。 */
    s_mock_sector_size = TEST_SECTOR_SIZE;
    s_mock_region_size = (2U * TEST_SECTOR_SIZE) - 1U;
    require(!nv_store_init(), "init should reject region < 2*sectorSize");
    require(s_close_count == 3U, "must close handle on undersized region");

    /* 2e. 溢出边界校验（2 * sectorSize 溢出 size_t）。 */
    s_mock_sector_size = (SIZE_MAX / 2U) + 1U;
    s_mock_region_size = SIZE_MAX;
    require(!nv_store_init(), "init should reject overflowing 2*sectorSize");
    require(s_close_count == 4U, "must close handle on overflow boundary");

    /* 3. 正常初始化与幂等性。 */
    s_mock_sector_size = TEST_SECTOR_SIZE;
    s_mock_region_size = TEST_REGION_SIZE;
    s_init_count = 0U;
    s_open_count = 0U;
    require(nv_store_init(), "normal init failed");
    require(nv_store_is_initialized(), "is_initialized should be true");
    require(s_init_count == 1U && s_open_count == 1U,
            "init should call NVS_init and NVS_open once");

    require(nv_store_init(), "second init should be idempotent");
    require(s_init_count == 1U && s_open_count == 1U,
            "second init must not re-open NVS");
}

static void test_empty_roundtrip_skip_and_pingpong(void)
{
    nv_store_binding_t out = make_sentinel();
    nv_store_binding_t sentinel = out;
    nv_store_binding_t b1 = make_binding(0x1001U, 0x0023U, 2U, 7U);
    nv_store_binding_t b2 = make_binding(0x1001U, 0x0023U, 2U, 8U);
    nv_store_binding_t b3 = make_binding(0x1002U, 0x0025U, 4U, 9U);
    uint8_t expected[NV_STORE_RECORD_SIZE];
    unsigned int prev_writes;
    unsigned int prev_erases;

    reset_flash_erased();
    reset_faults();

    /* 4. 全 0xFF 空白 Flash 返回 NV_STORE_EMPTY 且不改写 *out。 */
    require(nv_store_load(&out) == NV_STORE_EMPTY, "blank flash must be EMPTY");
    require(binding_eq(&out, &sentinel), "EMPTY load modified *out");

    /* 5. 首次保存写入 A 扇区（gen=1）并逐字节核对 24 B 线格式与 CRC。 */
    s_write_count = 0U;
    s_erase_count = 0U;
    require(nv_store_save(&b1) == NV_STORE_OK, "first save failed");
    require(s_write_count == 1U && s_erase_count == 1U,
            "first save should write and erase once");
    require(s_last_write_offset == 0U &&
            s_last_write_size == NV_STORE_RECORD_SIZE,
            "first save must target Sector A with 24 bytes");
    require(s_last_write_flags == (NVS_WRITE_ERASE | NVS_WRITE_POST_VERIFY),
            "save must use ERASE | POST_VERIFY flags");

    encode_raw_record(expected, NV_STORE_MAGIC, NV_STORE_SCHEMA_VERSION,
                      0U, 1U, &b1, 0U, true);
    require(memcmp(&s_flash[0], expected, NV_STORE_RECORD_SIZE) == 0,
            "wire format or CRC mismatch on Sector A");

    out = sentinel;
    require(nv_store_load(&out) == NV_STORE_OK, "load after first save failed");
    require(binding_eq(&out, &b1), "loaded binding mismatch after save 1");

    /* 6. 相同绑定重复保存须跳过 Flash 写入与擦除。 */
    prev_writes = s_write_count;
    prev_erases = s_erase_count;
    require(nv_store_save(&b1) == NV_STORE_OK, "unchanged save failed");
    require(s_write_count == prev_writes && s_erase_count == prev_erases,
            "unchanged save must skip flash write and erase");

    /* 7. 变更字段触发 A -> B -> A 乒乓写入（gen = 2, 3）。 */
    require(nv_store_save(&b2) == NV_STORE_OK, "second save failed");
    require(s_last_write_offset == TEST_SECTOR_SIZE,
            "second save must target Sector B");
    require(proto_get_u32_le(&s_flash[TEST_SECTOR_SIZE + 8U]) == 2U,
            "second save must have generation 2");
    require(nv_store_load(&out) == NV_STORE_OK && binding_eq(&out, &b2),
            "load must return newest binding from Sector B");

    require(nv_store_save(&b3) == NV_STORE_OK, "third save failed");
    require(s_last_write_offset == 0U, "third save must ping-pong to Sector A");
    require(proto_get_u32_le(&s_flash[8U]) == 3U,
            "third save must have generation 3");
    require(nv_store_load(&out) == NV_STORE_OK && binding_eq(&out, &b3),
            "load must return newest binding from Sector A");
}

static void test_power_fail_resilience(void)
{
    nv_store_binding_t a = make_binding(0x2001U, 0x0010U, 1U, 1U);
    nv_store_binding_t b = make_binding(0x2001U, 0x0010U, 1U, 2U);
    nv_store_binding_t c = make_binding(0x2001U, 0x0010U, 1U, 3U);
    nv_store_binding_t out;
    uint8_t raw[NV_STORE_RECORD_SIZE];
    unsigned int prev_writes;

    reset_flash_erased();
    reset_faults();

    /* A 有效（gen=3），B 为擦除态 -> 加载 A。 */
    encode_raw_record(raw, NV_STORE_MAGIC, NV_STORE_SCHEMA_VERSION,
                      0U, 3U, &a, 0U, true);
    write_sector_raw(0U, raw);
    require(nv_store_load(&out) == NV_STORE_OK && binding_eq(&out, &a),
            "should recover valid A when B is erased");

    /* B 写入中途位翻转（CRC 错误） -> 无缝回退加载 A。 */
    encode_raw_record(raw, NV_STORE_MAGIC, NV_STORE_SCHEMA_VERSION,
                      0U, 4U, &b, 0U, true);
    raw[15] ^= 0x40U;
    write_sector_raw(1U, raw);
    require(nv_store_load(&out) == NV_STORE_OK && binding_eq(&out, &a),
            "should recover valid A when newer B is corrupted");

    /* B 损坏时保存相同数据 A -> 仍跳过写入。 */
    prev_writes = s_write_count;
    require(nv_store_save(&a) == NV_STORE_OK && s_write_count == prev_writes,
            "save matching valid A should skip even if B is corrupt");

    /* B 损坏时保存新数据 C -> 覆盖 B（gen=4），写完前保留 A。 */
    require(nv_store_save(&c) == NV_STORE_OK, "save over corrupt B failed");
    require(s_last_write_offset == TEST_SECTOR_SIZE,
            "should overwrite corrupt B while keeping valid A intact");
    require(proto_get_u32_le(&s_flash[TEST_SECTOR_SIZE + 8U]) == 4U,
            "next gen after A(3) must be 4");
    require(nv_store_load(&out) == NV_STORE_OK && binding_eq(&out, &c),
            "load must return C from B");

    /* 损坏较旧的 A（gen=3） -> 仍正常加载较新的 B（gen=4）。 */
    s_flash[0] ^= 0xFFU;
    require(nv_store_load(&out) == NV_STORE_OK && binding_eq(&out, &c),
            "should load valid newer B when older A is corrupted");

    /* 双扇区均损坏后再次 save -> 写入 A 扇区（gen=1）自愈。 */
    s_flash[TEST_SECTOR_SIZE] ^= 0xFFU;
    require(nv_store_load(&out) == NV_STORE_ERR_CORRUPT,
            "both corrupt must return ERR_CORRUPT");
    require(nv_store_save(&b) == NV_STORE_OK, "save recovery failed");
    require(s_last_write_offset == 0U &&
            proto_get_u32_le(&s_flash[8U]) == 1U,
            "save after dual corrupt must reset to Sector A gen=1");
    require(nv_store_load(&out) == NV_STORE_OK && binding_eq(&out, &b),
            "load after recovery save failed");

    /* A 为擦除态、B 有效 -> 正常加载 B。 */
    reset_flash_erased();
    encode_raw_record(raw, NV_STORE_MAGIC, NV_STORE_SCHEMA_VERSION,
                      0U, 2U, &b, 0U, true);
    write_sector_raw(1U, raw);
    require(nv_store_load(&out) == NV_STORE_OK && binding_eq(&out, &b),
            "should load valid B when A is erased");

    /* A 与 B 均有效且代次相同时确定性选择 A，再写覆盖 B（gen+1）。 */
    encode_raw_record(raw, NV_STORE_MAGIC, NV_STORE_SCHEMA_VERSION,
                      0U, 5U, &a, 0U, true);
    write_sector_raw(0U, raw);
    encode_raw_record(raw, NV_STORE_MAGIC, NV_STORE_SCHEMA_VERSION,
                      0U, 5U, &b, 0U, true);
    write_sector_raw(1U, raw);
    require(nv_store_load(&out) == NV_STORE_OK && binding_eq(&out, &a),
            "equal generation must deterministically select Sector A");
    require(nv_store_save(&c) == NV_STORE_OK, "save after equal gen failed");
    require(s_last_write_offset == TEST_SECTOR_SIZE &&
            proto_get_u32_le(&s_flash[TEST_SECTOR_SIZE + 8U]) == 6U,
            "save after equal gen must target Sector B with gen+1");
    require(nv_store_load(&out) == NV_STORE_OK && binding_eq(&out, &c),
            "load after equal-gen save must return C");
}

static void test_corrupt_variants(void)
{
    nv_store_binding_t valid = make_binding(0x3001U, 0x0007U, 5U, 12U);
    nv_store_binding_t bad;
    nv_store_binding_t sentinel = make_sentinel();
    nv_store_binding_t out;
    uint8_t raw[NV_STORE_RECORD_SIZE];

    reset_faults();

    /* 单扇区损坏、另一扇区全 0xFF -> ERR_CORRUPT（非 EMPTY）。 */
    reset_flash_erased();
    s_flash[0] = 0x00U;
    out = sentinel;
    require(nv_store_load(&out) == NV_STORE_ERR_CORRUPT &&
            binding_eq(&out, &sentinel),
            "single corrupt byte + erased B must be ERR_CORRUPT");

    /* 对称场景：A 全 0xFF、B 损坏 -> ERR_CORRUPT（非 EMPTY）。 */
    reset_flash_erased();
    s_flash[TEST_SECTOR_SIZE] = 0x00U;
    out = sentinel;
    require(nv_store_load(&out) == NV_STORE_ERR_CORRUPT &&
            binding_eq(&out, &sentinel),
            "erased A + single corrupt byte in B must be ERR_CORRUPT");

    /* 魔数错误。 */
    reset_flash_erased();
    encode_raw_record(raw, 0xDEADBEEFU, NV_STORE_SCHEMA_VERSION,
                      0U, 1U, &valid, 0U, true);
    write_sector_raw(0U, raw);
    require(nv_store_load(&out) == NV_STORE_ERR_CORRUPT, "bad magic accepted");

    /* 版本号错误。 */
    encode_raw_record(raw, NV_STORE_MAGIC, 2U, 0U, 1U, &valid, 0U, true);
    write_sector_raw(0U, raw);
    require(nv_store_load(&out) == NV_STORE_ERR_CORRUPT, "bad version accepted");

    /* 保留字段非零。 */
    encode_raw_record(raw, NV_STORE_MAGIC, NV_STORE_SCHEMA_VERSION,
                      1U, 1U, &valid, 0U, true);
    write_sector_raw(0U, raw);
    require(nv_store_load(&out) == NV_STORE_ERR_CORRUPT,
            "non-zero reserved accepted");

    /* 标志位非零。 */
    encode_raw_record(raw, NV_STORE_MAGIC, NV_STORE_SCHEMA_VERSION,
                      0U, 1U, &valid, 1U, true);
    write_sector_raw(0U, raw);
    require(nv_store_load(&out) == NV_STORE_ERR_CORRUPT,
            "non-zero flags accepted");

    /* generation == 0。 */
    encode_raw_record(raw, NV_STORE_MAGIC, NV_STORE_SCHEMA_VERSION,
                      0U, 0U, &valid, 0U, true);
    write_sector_raw(0U, raw);
    require(nv_store_load(&out) == NV_STORE_ERR_CORRUPT,
            "generation 0 accepted");

    /* CRC 错误。 */
    encode_raw_record(raw, NV_STORE_MAGIC, NV_STORE_SCHEMA_VERSION,
                      0U, 1U, &valid, 0U, false);
    write_sector_raw(0U, raw);
    require(nv_store_load(&out) == NV_STORE_ERR_CORRUPT, "bad CRC accepted");

    /* 语义非法：slot_id >= 9。 */
    bad = valid;
    bad.slot_id = 9U;
    encode_raw_record(raw, NV_STORE_MAGIC, NV_STORE_SCHEMA_VERSION,
                      0U, 1U, &bad, 0U, true);
    write_sector_raw(0U, raw);
    require(nv_store_load(&out) == NV_STORE_ERR_CORRUPT,
            "corrupt slot_id accepted");

    /* 语义非法：sf_nom 不匹配。 */
    bad = valid;
    bad.sf_nom = (uint8_t)((valid.sf_nom + 1U) % PROTO_SUPERFRAMES_PER_CYCLE);
    encode_raw_record(raw, NV_STORE_MAGIC, NV_STORE_SCHEMA_VERSION,
                      0U, 1U, &bad, 0U, true);
    write_sector_raw(0U, raw);
    require(nv_store_load(&out) == NV_STORE_ERR_CORRUPT,
            "corrupt sf_nom accepted");

    /* 语义非法：local_ch 不匹配。 */
    bad = valid;
    bad.local_ch = (uint8_t)((valid.local_ch + 1U) % PROTO_CHANNEL_COUNT);
    encode_raw_record(raw, NV_STORE_MAGIC, NV_STORE_SCHEMA_VERSION,
                      0U, 1U, &bad, 0U, true);
    write_sector_raw(0U, raw);
    require(nv_store_load(&out) == NV_STORE_ERR_CORRUPT,
            "corrupt local_ch accepted");

    /* 语义非法：sched_ver > 63。 */
    bad = valid;
    bad.sched_ver = PROTO_SCHED_VER_MAX + 1U;
    encode_raw_record(raw, NV_STORE_MAGIC, NV_STORE_SCHEMA_VERSION,
                      0U, 1U, &bad, 0U, true);
    write_sector_raw(0U, raw);
    require(nv_store_load(&out) == NV_STORE_ERR_CORRUPT,
            "corrupt sched_ver accepted");
}

static void test_invalid_params_and_io_errors(void)
{
    nv_store_binding_t valid = make_binding(0x4001U, 0x0012U, 4U, 20U);
    nv_store_binding_t bad;
    nv_store_binding_t sentinel = make_sentinel();
    nv_store_binding_t out;
    unsigned int prev_writes;
    unsigned int prev_erases;

    reset_flash_erased();
    reset_faults();
    require(nv_store_save(&valid) == NV_STORE_OK, "seed valid record failed");

    prev_writes = s_write_count;
    prev_erases = s_erase_count;

    require(nv_store_save(NULL) == NV_STORE_ERR_PARAM, "NULL save");
    require(nv_store_load(NULL) == NV_STORE_ERR_PARAM, "NULL load");

    bad = valid;
    bad.slot_id = 9U;
    require(nv_store_save(&bad) == NV_STORE_ERR_PARAM, "bad slot_id");

    bad = valid;
    bad.sf_nom = (uint8_t)((valid.sf_nom + 1U) % PROTO_SUPERFRAMES_PER_CYCLE);
    require(nv_store_save(&bad) == NV_STORE_ERR_PARAM, "bad sf_nom");

    bad = valid;
    bad.local_ch = (uint8_t)((valid.local_ch + 1U) % PROTO_CHANNEL_COUNT);
    require(nv_store_save(&bad) == NV_STORE_ERR_PARAM, "bad local_ch");

    bad = valid;
    bad.sched_ver = 64U;
    require(nv_store_save(&bad) == NV_STORE_ERR_PARAM, "bad sched_ver");

    require(s_write_count == prev_writes && s_erase_count == prev_erases,
            "invalid save params must cause 0 writes and 0 erases");

    /* 读 A 失败。 */
    s_read_call_idx = 0;
    s_fail_read_call = 1;
    out = sentinel;
    require(nv_store_load(&out) == NV_STORE_ERR_IO &&
            binding_eq(&out, &sentinel),
            "read A failure should return ERR_IO without modifying *out");

    s_read_call_idx = 0;
    s_fail_read_call = 1;
    require(nv_store_save(&valid) == NV_STORE_ERR_IO,
            "save read A failure should return ERR_IO");

    /* 读 B 失败。 */
    s_read_call_idx = 0;
    s_fail_read_call = 2;
    out = sentinel;
    require(nv_store_load(&out) == NV_STORE_ERR_IO &&
            binding_eq(&out, &sentinel),
            "read B failure should return ERR_IO without modifying *out");

    s_read_call_idx = 0;
    s_fail_read_call = 2;
    require(nv_store_save(&valid) == NV_STORE_ERR_IO,
            "save read B failure should return ERR_IO");

    reset_faults();

    /* 写失败。 */
    bad = make_binding(0x4002U, 0x0012U, 4U, 21U);
    s_write_status = NVS_STATUS_ERROR;
    require(nv_store_save(&bad) == NV_STORE_ERR_IO,
            "write failure should return ERR_IO");
    reset_faults();

    /* 擦除 A 失败。 */
    s_erase_call_idx = 0;
    s_fail_erase_call = 1;
    require(nv_store_erase() == NV_STORE_ERR_IO,
            "erase A failure should return ERR_IO");

    /* 擦除 B 失败。 */
    s_erase_call_idx = 0;
    s_fail_erase_call = 2;
    require(nv_store_erase() == NV_STORE_ERR_IO,
            "erase B failure should return ERR_IO");

    reset_faults();
}

static void test_erase_and_generation_wrap(void)
{
    nv_store_binding_t b_old = make_binding(0x5001U, 0x0001U, 0U, 0U);
    nv_store_binding_t b_new = make_binding(0x5001U, 0x0001U, 0U, 1U);
    nv_store_binding_t b_third = make_binding(0x5001U, 0x0001U, 0U, 2U);
    nv_store_binding_t out;
    uint8_t raw_old[NV_STORE_RECORD_SIZE];
    uint8_t raw_new[NV_STORE_RECORD_SIZE];

    reset_flash_erased();
    reset_faults();

    /* 在扇区 2 写入标记，确保 nv_store_erase 只擦除 A 与 B。 */
    s_flash[2U * TEST_SECTOR_SIZE] = 0x5AU;
    require(nv_store_save(&b_old) == NV_STORE_OK, "save before erase failed");
    require(nv_store_save(&b_new) == NV_STORE_OK, "save B before erase failed");
    require(nv_store_erase() == NV_STORE_OK, "nv_store_erase failed");
    require(s_last_erase_offset == TEST_SECTOR_SIZE &&
            s_last_erase_size == TEST_SECTOR_SIZE,
            "erase must clear Sector B last with sectorSize");
    require(s_flash[2U * TEST_SECTOR_SIZE] == 0x5AU,
            "erase must not touch sectors beyond A/B");
    require(nv_store_load(&out) == NV_STORE_EMPTY,
            "load after erase must return EMPTY");

    /* A 活跃（gen=3）且 B 旧（gen=2）时第二次擦除失败 -> 不得复活 B。 */
    reset_flash_erased();
    reset_faults();
    require(nv_store_save(&b_old) == NV_STORE_OK, "half-erase A save 1 failed");
    require(nv_store_save(&b_new) == NV_STORE_OK, "half-erase A save 2 failed");
    require(nv_store_save(&b_third) == NV_STORE_OK,
            "half-erase A save 3 failed");
    s_erase_call_idx = 0;
    s_fail_erase_call = 2;
    require(nv_store_erase() == NV_STORE_ERR_IO,
            "half-erase A-active should return ERR_IO");
    require(s_last_erase_offset == 0U,
            "A-active erase must erase Sector B first and Sector A last");
    require(nv_store_load(&out) == NV_STORE_OK && binding_eq(&out, &b_third),
            "half-erase A-active must keep newer b3 and not resurrect b2");

    /* 对称场景：B 活跃（gen=2）且 A 旧（gen=1）时第二次擦除失败 -> 保留 B。 */
    reset_flash_erased();
    reset_faults();
    require(nv_store_save(&b_old) == NV_STORE_OK, "half-erase B save 1 failed");
    require(nv_store_save(&b_new) == NV_STORE_OK, "half-erase B save 2 failed");
    s_erase_call_idx = 0;
    s_fail_erase_call = 2;
    require(nv_store_erase() == NV_STORE_ERR_IO,
            "half-erase B-active should return ERR_IO");
    require(s_last_erase_offset == TEST_SECTOR_SIZE,
            "B-active erase must erase Sector A first and Sector B last");
    require(nv_store_load(&out) == NV_STORE_OK && binding_eq(&out, &b_new),
            "half-erase B-active must keep newer b2 and not resurrect b1");

    /* 扫描读失败时不阻塞恢复性全擦除（回退按 A -> B 顺序擦除）。 */
    reset_faults();
    s_read_call_idx = 0;
    s_fail_read_call = 1;
    require(nv_store_erase() == NV_STORE_OK,
            "erase must still succeed when scan read fails");
    require(s_last_erase_offset == TEST_SECTOR_SIZE,
            "fallback erase order must be A then B");
    reset_faults();
    require(nv_store_load(&out) == NV_STORE_EMPTY,
            "load after fallback erase must return EMPTY");

    /* 代次回绕：0xFFFFFFFF -> 1（跳过 0）。 */
    reset_flash_erased();
    encode_raw_record(raw_old, NV_STORE_MAGIC, NV_STORE_SCHEMA_VERSION,
                      0U, 0xFFFFFFFFU, &b_old, 0U, true);
    write_sector_raw(0U, raw_old);
    require(nv_store_load(&out) == NV_STORE_OK && binding_eq(&out, &b_old),
            "load gen=0xFFFFFFFF failed");

    require(nv_store_save(&b_new) == NV_STORE_OK, "wrap save failed");
    require(s_last_write_offset == TEST_SECTOR_SIZE,
            "wrap save must target Sector B");
    require(proto_get_u32_le(&s_flash[TEST_SECTOR_SIZE + 8U]) == 1U,
            "gen 0xFFFFFFFF must wrap to 1, skipping 0");
    require(nv_store_load(&out) == NV_STORE_OK && binding_eq(&out, &b_new),
            "load after wrap must pick gen=1 over 0xFFFFFFFF");

    /* 反向布局：A 为 gen=1，B 为 gen=0xFFFFFFFF -> 仍选中 A。 */
    reset_flash_erased();
    encode_raw_record(raw_new, NV_STORE_MAGIC, NV_STORE_SCHEMA_VERSION,
                      0U, 1U, &b_new, 0U, true);
    encode_raw_record(raw_old, NV_STORE_MAGIC, NV_STORE_SCHEMA_VERSION,
                      0U, 0xFFFFFFFFU, &b_old, 0U, true);
    write_sector_raw(0U, raw_new);
    write_sector_raw(1U, raw_old);
    require(nv_store_load(&out) == NV_STORE_OK && binding_eq(&out, &b_new),
            "reverse wrap layout must pick gen=1 in A over 0xFFFFFFFF in B");
}

int main(void)
{
    test_pre_init_and_init_failures();
    test_empty_roundtrip_skip_and_pingpong();
    test_power_fail_resilience();
    test_corrupt_variants();
    test_invalid_params_and_io_errors();
    test_erase_and_generation_wrap();

    (void)puts("nv_store_test: PASS");
    return EXIT_SUCCESS;
}
