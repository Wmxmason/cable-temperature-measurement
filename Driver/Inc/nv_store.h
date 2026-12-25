#ifndef NV_STORE_H
#define NV_STORE_H

#include <stdbool.h>
#include <stdint.h>

/*
 * A/B 双扇区掉电安全绑定持久化接口（零动态堆分配）。
 * 基于 TI NVS 内部 Flash 区域（Board_NVSINTERNAL）实现，
 * 记录固定 24 字节，所有多字节字段均采用按字节移位小端序编解码。
 */

#define NV_STORE_MAGIC          0x43544D4EU                                    /* 魔数 "CTMN" */
#define NV_STORE_SCHEMA_VERSION 1U                                             /* 记录格式版本号 */
#define NV_STORE_RECORD_SIZE    24U                                            /* 单条记录固定字节数 */

/**
 * @brief NVS 绑定存储操作状态码。
 */
typedef enum
{
    NV_STORE_OK = 0,                                                           /* 操作成功 */
    NV_STORE_EMPTY,                                                            /* 双扇区均为擦除态（全 0xFF） */
    NV_STORE_ERR_INIT,                                                         /* 模块尚未初始化 */
    NV_STORE_ERR_PARAM,                                                        /* 输入参数或绑定语义非法 */
    NV_STORE_ERR_IO,                                                           /* 底层 NVS 读写擦失败 */
    NV_STORE_ERR_CORRUPT                                                       /* 无有效记录且非全擦除态 */
} nv_store_status_t;

/**
 * @brief 传感器入网绑定持久化数据（仅保存稳定字段）。
 */
typedef struct
{
    uint16_t sensor_id;                                                        /* 传感器节点编号 */
    uint16_t area_id;                                                          /* 配对区域中继编号 */
    uint8_t slot_id;                                                           /* 区内槽位号（0..8） */
    uint8_t sf_nom;                                                            /* 标称 L1 上报超帧编号 */
    uint8_t local_ch;                                                          /* 区内射频信道编号（0..3） */
    uint8_t sched_ver;                                                         /* 排程版本号（0..63） */
} nv_store_binding_t;

/**
 * @brief 初始化内部 Flash NVS 绑定存储（幂等）。
 * @note 调用前须完成 Board_init()；要求区域容量至少容纳 2 个扇区且
 *       单扇区不小于 NV_STORE_RECORD_SIZE。
 * @return 初始化成功或已完成初始化返回 true，否则返回 false。
 */
bool nv_store_init(void);

/**
 * @brief 查询绑定存储模块是否已成功初始化。
 * @return 已初始化返回 true，否则返回 false。
 */
bool nv_store_is_initialized(void);

/**
 * @brief 从 A/B 双扇区加载最新有效的绑定记录。
 * @note 仅当返回 NV_STORE_OK 时更新 *out。
 * @param out 输出绑定结构体指针。
 * @return NV_STORE_OK / NV_STORE_EMPTY / NV_STORE_ERR_*。
 */
nv_store_status_t nv_store_load(nv_store_binding_t *out);

/**
 * @brief 将绑定记录以 A/B 乒乓方式掉电安全写入 Flash。
 * @note 若当前最新有效记录与 *in 完全一致，直接返回 NV_STORE_OK 且不触发
 *       擦写操作，以延长 Flash 寿命并避免不必要的中断延迟。
 * @param in 待保存的绑定结构体指针。
 * @return NV_STORE_OK / NV_STORE_ERR_*。
 */
nv_store_status_t nv_store_save(const nv_store_binding_t *in);

/**
 * @brief 擦除 A/B 两个绑定扇区（恢复为空态）。
 * @return NV_STORE_OK / NV_STORE_ERR_INIT / NV_STORE_ERR_IO。
 */
nv_store_status_t nv_store_erase(void);

#endif                                                                         /* NV_STORE_H */
