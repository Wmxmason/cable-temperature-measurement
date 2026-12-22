#ifndef PROTO_V3_H
#define PROTO_V3_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * V3.0 纯 C 协议编解码接口。
 * 约束：零动态堆分配；所有多字节字段均采用显式按字节移位的小端序编解码，
 * 禁止非对齐指针强转与 packed 结构体。
 */

/* 核心协议常量（V3.0 冻结规格）。 */
#define PROTO_CHANNEL_COUNT         4U                                         /* 射频信道总数（0..3） */
#define PROTO_SUPERFRAMES_PER_CYCLE 30U                                        /* 每采集周期超帧数 */
#define PROTO_MAX_SENSORS_PER_AREA  9U                                         /* 单区域最大传感器数 */
#define PROTO_RECORD_SIZE           10U                                        /* 标准数据记录字节数 */
#define PROTO_AGE_STEP_SEC          6U                                         /* age4 单步时长（秒） */
#define PROTO_AGE4_MAX              15U                                        /* age4 最大编码值 */
#define PROTO_RECORD_MAX_AGE_SEC    90U                                        /* 记录最大允许滞留秒数 */
#define PROTO_AGG_MAX_RECORDS_50K   8U                                         /* 50k 聚合帧最大记录数 */
#define PROTO_AGG_MAX_RECORDS_LRM   4U                                         /* LRM 聚合帧最大记录数 */
#define PROTO_FRAME_TYPE_SHIFT      5U                                         /* FrameCtrl 帧类型右移位 */
#define PROTO_FRAME_TYPE_MASK       0x07U                                      /* FrameCtrl 帧类型掩码 */
#define PROTO_SEQ12_MAX             4095U                                      /* seq12 最大序号（0..4095） */
#define PROTO_SEQ12_MASK            0x0FFFU                                    /* seq12 12 位掩码 */
#define PROTO_AGE4_MASK             0x0FU                                      /* age4 4 位掩码 */
#define PROTO_S_DATA_LEN            13U                                        /* S_DATA 载荷长度（字节） */
#define PROTO_S_ACK_LEN             5U                                         /* S_ACK 载荷长度（字节） */
#define PROTO_SLOT_ID_SHIFT         1U                                         /* FrameCtrl 槽位号左移位 */
#define PROTO_SLOT_ID_MASK          0x0FU                                      /* FrameCtrl 槽位号 4 位掩码 */
#define PROTO_FLAG_BIT0_MASK        0x01U                                      /* FrameCtrl bit0 标志掩码 */
#define PROTO_AREA_BCN_LEN          11U                                        /* AREA_BCN 载荷长度（字节） */
#define PROTO_JOIN_REQ_LEN          5U                                         /* JOIN_REQ 载荷长度（字节） */
#define PROTO_JOIN_RSP_LEN          9U                                         /* JOIN_RSP 载荷长度（字节） */
#define PROTO_OCCUPIED_MASK_ALL     0x01FFU                                    /* 9 槽位全占满掩码（bit0..8） */
#define PROTO_LOCAL_PHASE_COUNT     3U                                         /* 区内交错相位总数（0..2） */
#define PROTO_L2_MAX_ATTEMPTS       2U                                         /* L2 局部重传最大次数 */
#define PROTO_INVALID_SF            0xFFU                                      /* 非法超帧编号返回值 */
#define PROTO_AGG_HDR_LEN           7U                                         /* AGG_DATA 帧头长度（字节） */
#define PROTO_AGG_CRC32_LEN         4U                                         /* AGG_DATA CRC-32 长度（字节） */
#define PROTO_AGG_MIN_LEN           21U                                        /* AGG_DATA 最小载荷（k=1） */
#define PROTO_AGG_MAX_LEN_LRM       51U                                        /* AGG_DATA LRM 最大载荷（k=4） */
#define PROTO_AGG_MAX_LEN_50K       91U                                        /* AGG_DATA 50k 最大载荷（k=8） */
#define PROTO_SCHED_VER_MAX         63U                                        /* sched_ver 6 位最大值 */
#define PROTO_SCHED_VER_SHIFT       2U                                         /* sched_ver 左移位 */
#define PROTO_SCHED_VER_MASK        0x3FU                                      /* sched_ver 6 位掩码 */
#define PROTO_AGG_FLAG_LRM_MASK     0x02U                                      /* AGG_DATA LRM 标志掩码 */
#define PROTO_AGG_FLAG_200K_MASK    0x01U                                      /* AGG_DATA 200 kbps 预留掩码 */
#define PROTO_CHAIN_ACK_LEN         6U                                         /* CHAIN_ACK 载荷长度（字节） */
#define PROTO_KEEPALIVE_PROBE_LEN   7U                                         /* KEEPALIVE_PROBE 载荷长度（字节） */
#define PROTO_FLOW_CTRL_SHIFT       3U                                         /* CHAIN_ACK flow_ctrl 左移位 */
#define PROTO_FLOW_CTRL_MASK        0x03U                                      /* CHAIN_ACK flow_ctrl 2 位掩码 */
#define PROTO_CHAIN_ACK_RSV_MASK    0x06U                                      /* CHAIN_ACK 保留位 [2:1] 掩码 */
#define PROTO_PROBE_SUBTYPE_SHIFT   2U                                         /* KEEPALIVE_PROBE subtype 左移位 */
#define PROTO_PROBE_SUBTYPE_MASK    0x07U                                      /* KEEPALIVE_PROBE subtype 3 位掩码 */
#define PROTO_PROBE_RSV_MASK        0x02U                                      /* KEEPALIVE_PROBE 保留位 [1] 掩码 */

/**
 * @brief V3.0 帧类型枚举（对应 FrameCtrl 字节 bit[7:5]）。
 */
typedef enum
{
    PROTO_FRAME_S_DATA = 0U,                                                   /* 区内传感器上报（13 B） */
    PROTO_FRAME_S_ACK = 1U,                                                    /* 区内中继确认（5 B） */
    PROTO_FRAME_AREA_BCN = 2U,                                                 /* 区域信标（11 B） */
    PROTO_FRAME_JOIN_REQ = 3U,                                                 /* 入网/重入网请求（5 B） */
    PROTO_FRAME_JOIN_RSP = 4U,                                                 /* 入网响应（9 B） */
    PROTO_FRAME_AGG_DATA = 5U,                                                 /* 链式聚合数据（11+10k B） */
    PROTO_FRAME_CHAIN_ACK = 6U,                                                /* 链式确认（6 B） */
    PROTO_FRAME_KEEPALIVE_PROBE = 7U                                           /* 保活/探测/核验（7 B） */
} proto_frame_type_t;

/**
 * @brief 按小端序写入 16 位无符号整数。
 * @param dst 目标缓冲区（至少 2 字节）；若为 NULL 则直接返回。
 * @param val 待写入的数值。
 */
void proto_put_u16_le(uint8_t *dst, uint16_t val);

/**
 * @brief 按小端序读取 16 位无符号整数。
 * @param src 源缓冲区（至少 2 字节）；若为 NULL 则返回 0。
 * @return 解码后的 16 位无符号整数。
 */
uint16_t proto_get_u16_le(const uint8_t *src);

/**
 * @brief 按小端序写入 16 位有符号整数（二补码）。
 * @param dst 目标缓冲区（至少 2 字节）；若为 NULL 则直接返回。
 * @param val 待写入的数值。
 */
void proto_put_i16_le(uint8_t *dst, int16_t val);

/**
 * @brief 按小端序读取 16 位有符号整数（二补码）。
 * @param src 源缓冲区（至少 2 字节）；若为 NULL 则返回 0。
 * @return 解码后的 16 位有符号整数。
 */
int16_t proto_get_i16_le(const uint8_t *src);

/**
 * @brief 按小端序写入 32 位无符号整数。
 * @param dst 目标缓冲区（至少 4 字节）；若为 NULL 则直接返回。
 * @param val 待写入的数值。
 */
void proto_put_u32_le(uint8_t *dst, uint32_t val);

/**
 * @brief 按小端序读取 32 位无符号整数。
 * @param src 源缓冲区（至少 4 字节）；若为 NULL 则返回 0。
 * @return 解码后的 32 位无符号整数。
 */
uint32_t proto_get_u32_le(const uint8_t *src);

/**
 * @brief 计算 CRC-16/CCITT-FALSE 校验值。
 * @note 多项式 0x1021，初值 0xFFFF，无位反转，无输出异或。
 *       标准向量 "123456789" 结果为 0x29B1。
 * @param data 输入数据指针；若为 NULL 或 len 为 0，安全返回 0xFFFF。
 * @param len  输入数据字节数。
 * @return 16 位 CRC 校验值。
 */
uint16_t proto_crc16_ccitt(const uint8_t *data, size_t len);

/**
 * @brief 计算 CRC-32 IEEE 802.3 / 802.15.4g 校验值（64 字节半字节查表）。
 * @note 反转多项式 0xEDB88320，初值 0xFFFFFFFF，输出异或 0xFFFFFFFF。
 *       标准向量 "123456789" 结果为 0xCBF43926。
 * @param data 输入数据指针；若为 NULL 或 len 为 0，安全返回 0x00000000。
 * @param len  输入数据字节数。
 * @return 32 位 CRC 校验值。
 */
uint32_t proto_crc32_ieee(const uint8_t *data, size_t len);

/**
 * @brief 将相位误差 ticks 饱和限幅至 int16_t 范围 [-32768, 32767]。
 * @note 协议量化分辨率为 0.25 us/LSB。
 * @param err_ticks 原始 32 位有符号相位误差 ticks。
 * @return 限幅后的 16 位有符号相位误差 ticks。
 */
int16_t proto_clamp_phase_err_ticks(int32_t err_ticks);

/**
 * @brief 从帧首字节（FrameCtrl）预览提取 V3.0 帧类型。
 * @param buf  原始帧缓冲区指针。
 * @param len  原始帧字节数（至少为 1）。
 * @param type 输出帧类型指针。
 * @return 参数合法且提取成功返回 true，否则返回 false 且不修改 *type。
 */
bool proto_peek_frame_type(const uint8_t *buf,
                           size_t len,
                           proto_frame_type_t *type);

/**
 * @brief V3.0 10 字节标准数据记录（解包态）。
 */
typedef struct
{
    uint16_t area_id;                                                          /* 配对区域中继编号 */
    uint16_t sensor_id;                                                        /* 传感器节点编号 */
    int16_t temp_centi_c;                                                      /* 温度（0.01 C/LSB） */
    uint16_t hum_centi_pct;                                                    /* 湿度（0.01 %RH/LSB） */
    uint16_t seq12;                                                            /* 12 位循环序号（0..4095） */
    uint8_t age4;                                                              /* 4 位滞留年龄（0..15，6 s/步） */
} proto_record_t;

/**
 * @brief 打包 12 位序号与 4 位滞留年龄为 16 位字段 seq12_age4。
 * @note 编码格式为 (seq12 << 4) | age4，超出位宽的高位将被掩码截断。
 * @param seq12 12 位循环序号（0..4095）。
 * @param age4  4 位滞留年龄（0..15）。
 * @return 打包后的 16 位无符号值。
 */
uint16_t proto_pack_seq12_age4(uint16_t seq12, uint8_t age4);

/**
 * @brief 解包 16 位字段 seq12_age4 为 12 位序号与 4 位滞留年龄。
 * @param packed 打包后的 16 位无符号值。
 * @param seq12  输出序号指针（可为 NULL）。
 * @param age4   输出年龄指针（可为 NULL）。
 */
void proto_unpack_seq12_age4(uint16_t packed, uint16_t *seq12, uint8_t *age4);

/**
 * @brief 将标准数据记录按小端序编码为 10 字节线上格式。
 * @note 布局：[0..1] area_id, [2..3] sensor_id, [4..5] temp_centi_c,
 *             [6..7] hum_centi_pct, [8..9] seq12_age4。
 * @param rec 待编码记录指针（seq12 <= 4095 且 age4 <= 15）。
 * @param out 目标缓冲区（PROTO_RECORD_SIZE 字节）。
 * @return 参数合法且编码成功返回 true，否则返回 false。
 */
bool proto_record_encode(const proto_record_t *rec,
                         uint8_t out[PROTO_RECORD_SIZE]);

/**
 * @brief 将 10 字节小端序线上记录解码为标准数据记录结构体。
 * @param in  源缓冲区（PROTO_RECORD_SIZE 字节）。
 * @param rec 输出记录指针。
 * @return 参数合法且解码成功返回 true，否则返回 false。
 */
bool proto_record_decode(const uint8_t in[PROTO_RECORD_SIZE],
                         proto_record_t *rec);

/**
 * @brief 按经过秒数推进记录的滞留年龄 age4（防溢出）。
 * @note 每 6 秒增加 1 步；当累计年龄 >= 15（>= 90 s）时钳位为 15 并返回 false，
 *       表示记录已过期须淘汰。若初始 age4 >= 15，即使 delta_sec 为 0 也返回 false。
 * @param rec       待更新记录指针。
 * @param delta_sec 经过的秒数。
 * @return 未过期返回 true，参数为空或已过期返回 false。
 */
bool proto_record_advance_age(proto_record_t *rec, uint32_t delta_sec);

/**
 * @brief 区内传感器数据上报帧 S_DATA（13 字节 RF 载荷）。
 */
typedef struct
{
    uint8_t slot_id;                                                           /* 区内槽位号（0..8） */
    bool is_l2_retry;                                                          /* 0=L1 首次上报，1=L2 重传 */
    proto_record_t record;                                                     /* 10 B 标准记录 */
} proto_s_data_t;

/**
 * @brief 区内中继确认帧 S_ACK（5 字节 RF 载荷）。
 */
typedef struct
{
    uint8_t slot_id;                                                           /* 区内槽位号（0..8） */
    bool rejoin_req;                                                           /* bit0 标志：1=要求传感器重入网 */
    uint8_t echo_seq_low;                                                      /* 回显 Seq12 低 8 位 */
    uint8_t assigned_subslot;                                                  /* 分配子槽/SF_nom 提示 */
    int16_t phase_err_ticks;                                                   /* 相位误差（0.25 us/LSB） */
} proto_s_ack_t;

/**
 * @brief 编码区内传感器上报帧 S_DATA（13 字节）。
 * @note 布局：[0] FrameCtrl(type=0, slot_id[4:1], is_l2_retry[0]),
 *             [1..10] 10 B 标准记录,
 *             [11..12] IntraCRC-16/CCITT-FALSE（覆盖 [1..10]，小端序）。
 * @param frame   待编码帧指针（slot_id < 9）。
 * @param buf     目标缓冲区。
 * @param max_len 目标缓冲区容量（至少 PROTO_S_DATA_LEN）。
 * @return 成功返回 PROTO_S_DATA_LEN（13），失败返回 0。
 */
size_t proto_encode_s_data(const proto_s_data_t *frame,
                           uint8_t *buf,
                           size_t max_len);

/**
 * @brief 解码并校验区内传感器上报帧 S_DATA（13 字节）。
 * @note 校验帧长度、帧类型、slot_id 范围及 [1..10] 的 IntraCRC-16。
 * @param buf   源缓冲区。
 * @param len   源数据长度（必须等于 PROTO_S_DATA_LEN）。
 * @param frame 输出帧指针；校验失败时不被修改。
 * @return 校验通过且解码成功返回 true，否则返回 false。
 */
bool proto_decode_s_data(const uint8_t *buf,
                         size_t len,
                         proto_s_data_t *frame);

/**
 * @brief 编码区内中继确认帧 S_ACK（5 字节）。
 * @note 布局：[0] FrameCtrl(type=1, slot_id[4:1], rejoin_req[0]),
 *             [1] echo_seq_low, [2] assigned_subslot,
 *             [3..4] phase_err_ticks（i16 小端序）。
 * @param frame   待编码帧指针（slot_id < 9）。
 * @param buf     目标缓冲区。
 * @param max_len 目标缓冲区容量（至少 PROTO_S_ACK_LEN）。
 * @return 成功返回 PROTO_S_ACK_LEN（5），失败返回 0。
 */
size_t proto_encode_s_ack(const proto_s_ack_t *frame,
                          uint8_t *buf,
                          size_t max_len);

/**
 * @brief 解码并校验区内中继确认帧 S_ACK（5 字节）。
 * @param buf   源缓冲区。
 * @param len   源数据长度（必须等于 PROTO_S_ACK_LEN）。
 * @param frame 输出帧指针；校验失败时不被修改。
 * @return 校验通过且解码成功返回 true，否则返回 false。
 */
bool proto_decode_s_ack(const uint8_t *buf, size_t len, proto_s_ack_t *frame);

/**
 * @brief 区域信标帧 AREA_BCN（11 字节 RF 载荷）。
 */
typedef struct
{
    bool join_permit;                                                          /* 1=允许新传感器入网 */
    uint16_t area_id;                                                          /* 区域中继编号 */
    uint16_t sf_idx_epoch;                                                     /* 超帧序号/纪元 */
    uint16_t occupied_mask;                                                    /* 已占槽位掩码（bit0..8） */
    uint8_t sched_ver;                                                         /* 当前排程版本号（0..63） */
    uint8_t free_l2_offset;                                                    /* 下一空闲 L2 超帧偏移 */
    uint16_t rtc_stamp;                                                        /* 中继粗时标 */
} proto_area_bcn_t;

/**
 * @brief 传感器入网/重入网请求帧 JOIN_REQ（5 字节 RF 载荷）。
 */
typedef struct
{
    bool is_rejoin;                                                            /* 1=失步重入网，0=首次入网 */
    uint16_t target_area_id;                                                   /* 目标最强 RSSI 中继编号 */
    uint16_t sensor_id;                                                        /* 传感器节点编号 */
} proto_join_req_t;

/**
 * @brief 区域中继入网响应帧 JOIN_RSP（9 字节 RF 载荷）。
 */
typedef struct
{
    uint8_t slot_id;                                                           /* 分配槽位号（0..8，拒绝时为 0） */
    bool accepted;                                                             /* 1=接受配对，0=满额拒绝 */
    uint16_t area_id;                                                          /* 区域中继编号 */
    uint16_t sensor_id;                                                        /* 回显传感器节点编号 */
    uint8_t sf_nom;                                                            /* 分配标称超帧（0..29） */
    uint8_t local_ch;                                                          /* 分配区内信道（0..3） */
    int16_t phase_err_ticks;                                                   /* 初始相位纠偏（0.25 us/LSB） */
} proto_join_rsp_t;

/**
 * @brief 编码区域信标帧 AREA_BCN（11 字节）。
 * @note 布局：[0] FrameCtrl(type=2, 0, join_permit[0]),
 *             [1..2] area_id, [3..4] sf_idx_epoch, [5..6] occupied_mask,
 *             [7] sched_ver, [8] free_l2_offset, [9..10] rtc_stamp（均为 LE）。
 * @param frame   待编码帧指针（occupied_mask <= 0x01FF，sched_ver <= 63）。
 * @param buf     目标缓冲区。
 * @param max_len 目标缓冲区容量（至少 PROTO_AREA_BCN_LEN）。
 * @return 成功返回 PROTO_AREA_BCN_LEN（11），失败返回 0。
 */
size_t proto_encode_area_bcn(const proto_area_bcn_t *frame,
                             uint8_t *buf,
                             size_t max_len);

/**
 * @brief 解码并校验区域信标帧 AREA_BCN（11 字节）。
 * @note 校验帧类型、保留位 [4:1]==0、occupied_mask <= 0x01FF 及 sched_ver <= 63。
 * @param buf   源缓冲区。
 * @param len   源数据长度（必须等于 PROTO_AREA_BCN_LEN）。
 * @param frame 输出帧指针；校验失败时不被修改。
 * @return 校验通过且解码成功返回 true，否则返回 false。
 */
bool proto_decode_area_bcn(const uint8_t *buf,
                           size_t len,
                           proto_area_bcn_t *frame);

/**
 * @brief 编码传感器入网请求帧 JOIN_REQ（5 字节）。
 * @note 布局：[0] FrameCtrl(type=3, 0, is_rejoin[0]),
 *             [1..2] target_area_id, [3..4] sensor_id（均为 LE）。
 * @param frame   待编码帧指针。
 * @param buf     目标缓冲区。
 * @param max_len 目标缓冲区容量（至少 PROTO_JOIN_REQ_LEN）。
 * @return 成功返回 PROTO_JOIN_REQ_LEN（5），失败返回 0。
 */
size_t proto_encode_join_req(const proto_join_req_t *frame,
                             uint8_t *buf,
                             size_t max_len);

/**
 * @brief 解码并校验传感器入网请求帧 JOIN_REQ（5 字节）。
 * @note 校验帧类型及保留位 [4:1]==0。
 * @param buf   源缓冲区。
 * @param len   源数据长度（必须等于 PROTO_JOIN_REQ_LEN）。
 * @param frame 输出帧指针；校验失败时不被修改。
 * @return 校验通过且解码成功返回 true，否则返回 false。
 */
bool proto_decode_join_req(const uint8_t *buf,
                           size_t len,
                           proto_join_req_t *frame);

/**
 * @brief 编码区域中继入网响应帧 JOIN_RSP（9 字节）。
 * @note 布局：[0] FrameCtrl(type=4, slot_id[4:1], accepted[0]),
 *             [1..2] area_id, [3..4] sensor_id, [5] sf_nom, [6] local_ch,
 *             [7..8] phase_err_ticks（i16 小端序）。
 *       当 accepted 为 true 时校验 slot_id < 9、sf_nom < 30、local_ch < 4。
 * @param frame   待编码帧指针。
 * @param buf     目标缓冲区。
 * @param max_len 目标缓冲区容量（至少 PROTO_JOIN_RSP_LEN）。
 * @return 成功返回 PROTO_JOIN_RSP_LEN（9），失败返回 0。
 */
size_t proto_encode_join_rsp(const proto_join_rsp_t *frame,
                             uint8_t *buf,
                             size_t max_len);

/**
 * @brief 解码并校验区域中继入网响应帧 JOIN_RSP（9 字节）。
 * @note 当 accepted 为 true 时校验 slot_id < 9、sf_nom < 30、local_ch < 4。
 * @param buf   源缓冲区。
 * @param len   源数据长度（必须等于 PROTO_JOIN_RSP_LEN）。
 * @param frame 输出帧指针；校验失败时不被修改。
 * @return 校验通过且解码成功返回 true，否则返回 false。
 */
bool proto_decode_join_rsp(const uint8_t *buf,
                           size_t len,
                           proto_join_rsp_t *frame);

/**
 * @brief 计算指定区域中继的区内射频信道编号（四频复用）。
 * @param area_id 区域中继编号。
 * @return 信道编号（0..3，对应 f0..f3）。
 */
uint8_t proto_local_channel(uint16_t area_id);

/**
 * @brief 计算指定区域与槽位的标称 L1 上报超帧编号（三相交错）。
 * @note 公式：SF_nom = (3 * slot_id + area_id % 3) % 30。
 * @param area_id 区域中继编号。
 * @param slot_id 区内槽位号（0..8）。
 * @return 标称超帧编号（0..29）；slot_id >= 9 时返回 PROTO_INVALID_SF。
 */
uint8_t proto_local_sf_nom(uint16_t area_id, uint8_t slot_id);

/**
 * @brief 计算指定区域、槽位及重传次数的 L2 局部重传超帧编号。
 * @note 公式：SF_retry = (SF_nom + attempt) % 30，attempt 仅允许 1 或 2。
 * @param area_id 区域中继编号。
 * @param slot_id 区内槽位号（0..8）。
 * @param attempt 重传序号（1 或 2）。
 * @return 重传超帧编号（0..29）；参数越界时返回 PROTO_INVALID_SF。
 */
uint8_t proto_local_l2_retry_sf(uint16_t area_id,
                                uint8_t slot_id,
                                uint8_t attempt);

/**
 * @brief 判断指定超帧是否包含旁路合并窗口 W_byp。
 * @note 每 3 个超帧（3.0 s）的末帧（sf_idx % 3 == 2）将 P24..P29 合并为 W_byp。
 * @param sf_idx 超帧序号（0..29 或连续递增序号）。
 * @return 含 W_byp 返回 true，否则返回 false。
 */
bool proto_is_wbyp_superframe(uint32_t sf_idx);

/**
 * @brief 中继链动态聚合数据帧 AGG_DATA（11 + 10*k 字节 RF 载荷）。
 */
typedef struct
{
    bool is_bypass;                                                            /* 1=旁路帧，0=常规主路帧 */
    bool is_lrm;                                                               /* 1=W_byp 5 kbps LRM，0=50 kbps */
    bool rate_200k;                                                            /* 预留 200 kbps 演进标志 */
    uint8_t sched_ver;                                                         /* 排程表版本号（0..63） */
    uint16_t hop_dst;                                                          /* 本跳接收中继编号 */
    uint16_t hop_src;                                                          /* 本跳发送中继编号 */
    uint8_t batch_seq;                                                         /* 单跳批次确认序号 */
    uint8_t record_count;                                                      /* 携带记录条数（50k:1..8, LRM:1..4） */
    proto_record_t records[PROTO_AGG_MAX_RECORDS_50K];                         /* 标准记录数组 */
} proto_agg_data_t;

/**
 * @brief 编码中继链动态聚合数据帧 AGG_DATA（21..91 字节）。
 * @note 布局：[0] FrameCtrl(type=5, rec_count[4:1], is_bypass[0]),
 *             [1] (sched_ver[7:2], is_lrm[1], rate_200k[0]),
 *             [2..3] hop_dst, [4..5] hop_src, [6] batch_seq,
 *             [7..7+10k-1] k 条标准记录,
 *             [7+10k..7+10k+3] CRC-32 IEEE（覆盖 [0..7+10k-1]，小端序）。
 * @param frame   待编码帧指针（sched_ver <= 63，is_lrm 与 rate_200k 互斥，
 *                LRM k=1..4，50k k=1..8）。
 * @param buf     目标缓冲区。
 * @param max_len 目标缓冲区容量。
 * @return 成功返回总字节数（11 + 10*k），失败返回 0。
 */
size_t proto_encode_agg_data(const proto_agg_data_t *frame,
                             uint8_t *buf,
                             size_t max_len);

/**
 * @brief 解码并校验中继链动态聚合数据帧 AGG_DATA。
 * @note 校验帧长度、帧类型、is_lrm/rate_200k 互斥、记录数上限及整帧 IEEE CRC-32。
 * @param buf   源缓冲区。
 * @param len   源数据字节数。
 * @param frame 输出帧指针；校验失败时不被修改。
 * @return 校验通过且解码成功返回 true，否则返回 false。
 */
bool proto_decode_agg_data(const uint8_t *buf,
                           size_t len,
                           proto_agg_data_t *frame);

/**
 * @brief CHAIN_ACK 三态反压流控码（编码值 3 为非法）。
 */
typedef enum
{
    PROTO_FLOW_OK = 0U,                                                        /* 绿区正常：全速发送 */
    PROTO_FLOW_WARN_PACE = 1U,                                                 /* 黄区预警：隔槽半速 */
    PROTO_FLOW_BUSY_HOLD = 2U                                                  /* 红区拒收：清失败计数并退避 1 s */
} proto_flow_ctrl_t;

/**
 * @brief KEEPALIVE_PROBE 帧子类型（编码值 3..7 为非法）。
 */
typedef enum
{
    PROTO_PROBE_KEEPALIVE_SYNC = 0U,                                           /* 10 s 空闲保活对时 */
    PROTO_PROBE_LINK_PROBE = 1U,                                               /* 旁路期 10 s 恢复探测 */
    PROTO_PROBE_SYNC_VERIFY = 2U                                               /* SYNC_LOST 解锁校时验证 */
} proto_probe_subtype_t;

/**
 * @brief 中继链确认帧 CHAIN_ACK（6 字节 RF 载荷）。
 */
typedef struct
{
    proto_flow_ctrl_t flow_ctrl;                                               /* 三态流控码（0..2，3 非法） */
    bool is_bypass_ack;                                                        /* 1=旁路链确认，0=常规主路确认 */
    uint8_t echo_batch_seq;                                                    /* 回显单跳批次确认序号 */
    uint8_t sched_ver;                                                         /* 当前排程表版本号（0..63） */
    uint8_t sync_level;                                                        /* 发送方时钟树层级（0=汇聚根） */
    int16_t phase_err_ticks;                                                   /* 相位误差（0.25 us/LSB） */
} proto_chain_ack_t;

/**
 * @brief 中继链保活/探测/校时帧 KEEPALIVE_PROBE（7 字节 RF 载荷）。
 */
typedef struct
{
    proto_probe_subtype_t subtype;                                             /* 子类型（0=保活，1=探测，2=校时） */
    bool is_reply;                                                             /* 0=请求，1=回复 */
    uint16_t hop_dst;                                                          /* 本跳接收中继编号 */
    uint16_t hop_src;                                                          /* 本跳发送中继编号 */
    uint8_t probe_seq;                                                         /* 探测/保活序号 */
    int8_t level_or_rssi;                                                      /* 请求携层级，回复携实测 RSSI(dBm) */
} proto_keepalive_probe_t;

/**
 * @brief 编码中继链确认帧 CHAIN_ACK（6 字节）。
 * @note 布局：[0] FrameCtrl(type=6, flow_ctrl[4:3], rsv[2:1]=0, bypass[0]),
 *             [1] echo_batch_seq, [2] sched_ver, [3] sync_level,
 *             [4..5] phase_err_ticks（i16 小端序）。
 * @param frame   待编码帧指针（flow_ctrl 仅允许 0..2，sched_ver <= 63）。
 * @param buf     目标缓冲区。
 * @param max_len 目标缓冲区容量（至少 PROTO_CHAIN_ACK_LEN）。
 * @return 成功返回 PROTO_CHAIN_ACK_LEN（6），失败返回 0。
 */
size_t proto_encode_chain_ack(const proto_chain_ack_t *frame,
                              uint8_t *buf,
                              size_t max_len);

/**
 * @brief 解码并校验中继链确认帧 CHAIN_ACK（6 字节）。
 * @note 校验帧类型、保留位 [2:1]==0、flow_ctrl <= 2 及 sched_ver <= 63。
 * @param buf   源缓冲区。
 * @param len   源数据长度（必须等于 PROTO_CHAIN_ACK_LEN）。
 * @param frame 输出帧指针；校验失败时不被修改。
 * @return 校验通过且解码成功返回 true，否则返回 false。
 */
bool proto_decode_chain_ack(const uint8_t *buf,
                            size_t len,
                            proto_chain_ack_t *frame);

/**
 * @brief 编码中继链保活/探测/校时帧 KEEPALIVE_PROBE（7 字节）。
 * @note 布局：[0] FrameCtrl(type=7, subtype[4:2], rsv[1]=0, is_reply[0]),
 *             [1..2] hop_dst, [3..4] hop_src, [5] probe_seq,
 *             [6] level_or_rssi（i8 二补码）。
 * @param frame   待编码帧指针（subtype 仅允许 0..2）。
 * @param buf     目标缓冲区。
 * @param max_len 目标缓冲区容量（至少 PROTO_KEEPALIVE_PROBE_LEN）。
 * @return 成功返回 PROTO_KEEPALIVE_PROBE_LEN（7），失败返回 0。
 */
size_t proto_encode_keepalive_probe(const proto_keepalive_probe_t *frame,
                                    uint8_t *buf,
                                    size_t max_len);

/**
 * @brief 解码并校验中继链保活/探测/校时帧 KEEPALIVE_PROBE（7 字节）。
 * @note 校验帧类型、保留位 [1]==0 及 subtype <= 2。
 * @param buf   源缓冲区。
 * @param len   源数据长度（必须等于 PROTO_KEEPALIVE_PROBE_LEN）。
 * @param frame 输出帧指针；校验失败时不被修改。
 * @return 校验通过且解码成功返回 true，否则返回 false。
 */
bool proto_decode_keepalive_probe(const uint8_t *buf,
                                  size_t len,
                                  proto_keepalive_probe_t *frame);

#endif                                                                         /* PROTO_V3_H */
