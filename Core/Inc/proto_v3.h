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

#endif                                                                         /* PROTO_V3_H */
