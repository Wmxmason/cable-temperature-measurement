#ifndef INTRA_AREA_MGR_H
#define INTRA_AREA_MGR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "proto_v3.h"

/*
 * V3.0 区域传感器 9 槽位管理与快照版本退役引擎接口。
 * 约束：纯 C99、零动态堆分配、无浮点运算、硬件与 RTOS 无关。
 */

#define INTRA_AREA_INVALID_SLOT      PROTO_MAX_SENSORS_PER_AREA                /* 未命中或非法槽位返回值（9） */
#define INTRA_AREA_SRAM_BUDGET_BYTES 350U                                      /* 模块静态 SRAM 预算上限（B） */

/**
 * @brief 单个区域传感器槽位上下文。
 */
typedef struct
{
    proto_record_t record;                                                     /* 最新已剥离 CRC 的 10 B 记录 */
    uint16_t sensor_id;                                                        /* 绑定传感器节点编号 */
    uint16_t last_rx_seq12;                                                    /* 最近接收的 12 位序号 */
    uint16_t ver;                                                              /* 单调覆盖版本号（模 65536 回绕） */
    uint8_t sf_nom;                                                            /* 分配标称 L1 超帧（0..29） */
    uint8_t wait_age_sec;                                                      /* 本地等待秒数（0..255 饱和） */
    uint8_t age_rem_sec;                                                       /* 亚 6 秒累积器（0..5） */
    bool occupied;                                                             /* 槽位已分配标志 */
    bool has_rx_seq;                                                           /* 已接收首包序号标志 */
    bool pending;                                                              /* 待上游聚合转发标志 */
} intra_area_slot_t;

/**
 * @brief 区域传感器 9 槽位管理器实例（静态分配，零堆占用）。
 */
typedef struct
{
    uint16_t area_id;                                                          /* 本区域中继编号 */
    uint16_t occupied_mask;                                                    /* 已占槽位掩码（bit0..8） */
    uint16_t dropped_expired_count;                                            /* 过期淘汰诊断计数（模回绕） */
    uint8_t local_ch;                                                          /* 区内射频信道（0..3） */
    uint8_t active_count;                                                      /* 已占槽位数量（0..9） */
    intra_area_slot_t slots[PROTO_MAX_SENSORS_PER_AREA];                       /* 固定 9 槽位表 */
} intra_area_mgr_t;

/**
 * @brief 供链式聚合队列锁存的槽位快照令牌。
 */
typedef struct
{
    uint8_t slot_id;                                                           /* 目标槽位号（0..8） */
    uint16_t snap_ver;                                                         /* 锁存时刻槽位版本号 */
} intra_area_snap_t;

/**
 * @brief 初始化区域传感器槽位管理器实例。
 * @param mgr     待初始化管理器指针。
 * @param area_id 本区域中继编号。
 * @return 参数合法且初始化成功返回 true，否则返回 false。
 */
bool intra_area_mgr_init(intra_area_mgr_t *mgr, uint16_t area_id);

/**
 * @brief 获取当前已占槽位掩码（bit0..8）。
 * @param mgr 管理器指针；若为 NULL 则返回 0。
 * @return 9 位已占槽位掩码。
 */
uint16_t intra_area_mgr_occupied_mask(const intra_area_mgr_t *mgr);

/**
 * @brief 获取当前已占槽位数量（0..9）。
 * @param mgr 管理器指针；若为 NULL 则返回 0。
 * @return 已占槽位总数。
 */
uint8_t intra_area_mgr_active_count(const intra_area_mgr_t *mgr);

/**
 * @brief 获取当前处于 pending 待转发状态的记录数。
 * @param mgr 管理器指针；若为 NULL 则返回 0。
 * @return 待转发记录总数。
 */
uint8_t intra_area_mgr_pending_count(const intra_area_mgr_t *mgr);

/**
 * @brief 获取所有 pending 槽位中的最大本地等待秒数。
 * @param mgr 管理器指针；若为 NULL 或无 pending 记录则返回 0。
 * @return 最大等待秒数（0..255）。
 */
uint8_t intra_area_mgr_max_wait_age_sec(const intra_area_mgr_t *mgr);

/**
 * @brief 按传感器编号查找其已占用的槽位号。
 * @param mgr       管理器指针。
 * @param sensor_id 目标传感器节点编号。
 * @return 命中返回槽位号（0..8），未命中或参数为空返回 INTRA_AREA_INVALID_SLOT。
 */
uint8_t intra_area_mgr_find_slot(const intra_area_mgr_t *mgr,
                                 uint16_t sensor_id);

/**
 * @brief 驱逐指定已占槽位并递增版本号以失效历史快照。
 * @param mgr     管理器指针。
 * @param slot_id 待驱逐槽位号（0..8）。
 * @return 槽位有效且驱逐成功返回 true，否则返回 false。
 */
bool intra_area_mgr_evict_slot(intra_area_mgr_t *mgr, uint8_t slot_id);

/**
 * @brief 计算避开所有已占槽位 L2 重传超帧的下一空闲 L2 超帧偏移。
 * @param mgr          管理器指针。
 * @param sf_idx_epoch 当前超帧序号/纪元。
 * @return 偏移值（1..30）；空表或参数为空时返回 1。
 */
uint8_t intra_area_mgr_next_free_l2_offset(const intra_area_mgr_t *mgr,
                                           uint16_t sf_idx_epoch);

/**
 * @brief 构造本区域信标帧 AREA_BCN。
 * @note 若 sync_valid 为 false 或 sched_ver > 63，返回 false 以强制静默信标。
 * @param mgr          管理器指针。
 * @param sf_idx_epoch 当前超帧序号/纪元。
 * @param sched_ver    当前排程版本号（0..63）。
 * @param rtc_stamp    中继粗时标。
 * @param sync_valid   本地时钟同步有效标志。
 * @param out_bcn      输出信标结构体指针。
 * @return 构造成功返回 true，否则返回 false。
 */
bool intra_area_mgr_build_bcn(const intra_area_mgr_t *mgr,
                              uint16_t sf_idx_epoch,
                              uint8_t sched_ver,
                              uint16_t rtc_stamp,
                              bool sync_valid,
                              proto_area_bcn_t *out_bcn);

/**
 * @brief 处理传感器入网/重入网请求帧 JOIN_REQ 并生成响应帧 JOIN_RSP。
 * @note 他区请求返回 false；已占同传感器幂等复用原槽位并允许 seq12=0 重上报；
 *       9 槽全满时返回 true 且 out_rsp->accepted 为 false。
 * @param mgr             管理器指针。
 * @param req             已解码的入网请求帧指针。
 * @param phase_err_ticks 实测相位误差 ticks（0.25 us/LSB）。
 * @param out_rsp         输出入网响应帧指针。
 * @return 本区已处理并生成响应返回 true，参数非法或他区请求返回 false。
 */
bool intra_area_mgr_on_join_req(intra_area_mgr_t *mgr,
                                const proto_join_req_t *req,
                                int16_t phase_err_ticks,
                                proto_join_rsp_t *out_rsp);

/**
 * @brief 处理已解码的区内上报帧 S_DATA 并生成确认帧 S_ACK。
 * @note 同 seq12 重复帧幂等不覆写；未占槽或 sensor_id 不匹配回 rejoin_req=true；
 *       age4 >= 15 的过期记录直接淘汰并计数，仍回常规 S_ACK 避免死重试。
 * @param mgr             管理器指针。
 * @param data            已解码的 S_DATA 帧指针。
 * @param phase_err_ticks 实测相位误差 ticks（0.25 us/LSB）。
 * @param out_ack         输出 S_ACK 帧指针。
 * @return 本区已处理并生成 ACK 返回 true，参数非法或他区帧返回 false。
 */
bool intra_area_mgr_on_s_data(intra_area_mgr_t *mgr,
                              const proto_s_data_t *data,
                              int16_t phase_err_ticks,
                              proto_s_ack_t *out_ack);

/**
 * @brief 校验并处理原始 13 字节 S_DATA 载荷并生成 S_ACK。
 * @note 内部调用 proto_decode_s_data 校验并剥离 2 B IntraCRC-16。
 * @param mgr             管理器指针。
 * @param raw_buf         原始帧缓冲区指针。
 * @param raw_len         原始帧字节数。
 * @param phase_err_ticks 实测相位误差 ticks（0.25 us/LSB）。
 * @param out_ack         输出 S_ACK 帧指针。
 * @return 校验通过并已处理返回 true，否则返回 false 且不污染槽位。
 */
bool intra_area_mgr_on_s_data_raw(intra_area_mgr_t *mgr,
                                  const uint8_t *raw_buf,
                                  size_t raw_len,
                                  int16_t phase_err_ticks,
                                  proto_s_ack_t *out_ack);

/**
 * @brief 按 wait_age_sec 降序（同龄按 slot_id 升序）选取待转发快照。
 * @note 本函数只读不清除 pending，待下游确认后再按快照版本号精准退役。
 * @param mgr               管理器指针。
 * @param max_count         最多选取条数。
 * @param exclude_slot_mask 需跳过的槽位掩码（bit0..8）。
 * @param out_records       输出记录数组（容量至少 max_count）。
 * @param out_snaps         输出快照令牌数组（容量至少 max_count）。
 * @return 实际选取条数。
 */
uint8_t intra_area_mgr_pick_pending(const intra_area_mgr_t *mgr,
                                    uint8_t max_count,
                                    uint16_t exclude_slot_mask,
                                    proto_record_t *out_records,
                                    intra_area_snap_t *out_snaps);

/**
 * @brief 按快照版本号精准退役单条 pending 记录（防覆写撕裂）。
 * @note 仅当槽位 occupied && pending && ver == snap->snap_ver 时清除 pending。
 * @param mgr  管理器指针。
 * @param snap 待退役快照令牌指针。
 * @return 命中且成功退役返回 true，版本不匹配或无效返回 false。
 */
bool intra_area_mgr_retire_snapshot(intra_area_mgr_t *mgr,
                                    const intra_area_snap_t *snap);

/**
 * @brief 批量按快照版本号退役多条 pending 记录。
 * @param mgr   管理器指针。
 * @param snaps 快照令牌数组指针。
 * @param count 快照令牌个数。
 * @return 实际成功退役的条数。
 */
uint8_t intra_area_mgr_retire_batch(intra_area_mgr_t *mgr,
                                    const intra_area_snap_t *snaps,
                                    uint8_t count);

/**
 * @brief 推进所有 pending 槽位的等待时间与 age4，并淘汰 >=90 s 过期记录。
 * @note 使用亚 6 秒累积器 age_rem_sec 保证 1 s 节拍无截断损失推进 age4。
 * @param mgr       管理器指针。
 * @param delta_sec 本次推进秒数（无溢出防卫）。
 * @return 本轮过期淘汰的记录条数。
 */
uint8_t intra_area_mgr_tick(intra_area_mgr_t *mgr, uint32_t delta_sec);

#endif                                                                         /* INTRA_AREA_MGR_H */
