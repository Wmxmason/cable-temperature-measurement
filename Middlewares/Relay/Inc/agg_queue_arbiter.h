#ifndef AGG_QUEUE_ARBITER_H
#define AGG_QUEUE_ARBITER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "intra_area_mgr.h"
#include "proto_v3.h"

/*
 * V3.0 链式转发队列、三态反压流控、邻近加权混合仲裁与 LRM 拆包引擎接口。
 * 约束：纯 C99、零动态堆分配、无浮点运算、硬件与 RTOS 无关。
 */

#define AGG_QFWD_CAPACITY            64U                                       /* 上游转发环形队列容量（条） */
#define AGG_FLOW_YELLOW_THRESHOLD    40U                                       /* 黄区预警门限（40..55） */
#define AGG_FLOW_RED_THRESHOLD       56U                                       /* 红区拒收门限（>= 56） */
#define AGG_LOCAL_AGE_MED_SEC        30U                                       /* 本地等待 >=30 s 切 4:4 */
#define AGG_LOCAL_AGE_HIGH_SEC       60U                                       /* 本地等待 >=60 s 切 0:8 */
#define AGG_BUSY_HOLD_BACKOFF_SF     1U                                        /* BUSY_HOLD 退避超帧数（1 s） */
#define AGG_SRAM_BUDGET_BYTES        1150U                                     /* 模块静态 SRAM 预算上限（B） */

/**
 * @brief 上游转发队列单条紧凑记录（12 B 精确对齐）。
 */
typedef struct
{
    uint16_t area_id;                                                          /* 配对区域中继编号 */
    uint16_t sensor_id;                                                        /* 传感器节点编号 */
    int16_t temp_centi_c;                                                      /* 温度（0.01 C/LSB） */
    uint16_t hum_centi_pct;                                                    /* 湿度（0.01 %RH/LSB） */
    uint16_t seq12;                                                            /* 12 位循环序号（0..4095） */
    uint8_t age4;                                                              /* 4 位滞留年龄（0..14，6 s/步） */
    uint8_t age_rem_sec;                                                       /* 亚 6 秒累积器（0..5） */
} agg_fwd_entry_t;

/**
 * @brief 在途聚合批次单条条目（16 B 精确对齐）。
 */
typedef struct
{
    agg_fwd_entry_t entry;                                                     /* 标准记录与亚 6 秒老化状态 */
    uint16_t snap_ver;                                                         /* 本地槽位快照版本号 */
    uint8_t slot_id;                                                           /* 本地槽位号（0..8，转发项为 9） */
    bool from_local;                                                           /* true=本地 LSlot，false=Q_fwd */
} agg_inflight_item_t;

/**
 * @brief 当前在途聚合批次及 LRM 分段上下文。
 */
typedef struct
{
    agg_inflight_item_t items[PROTO_AGG_MAX_RECORDS_50K];                      /* 未确认记录数组（最多 8 条） */
    uint8_t total_count;                                                       /* 未确认总条数（0..8） */
    uint8_t tx_count;                                                          /* 当前在途帧携带前导条数 */
    uint8_t batch_seq;                                                         /* 当前在途帧单跳批次序号 */
    bool batch_seq_valid;                                                      /* batch_seq 有效标志 */
    bool tx_is_lrm;                                                            /* 当前在途帧是否为 LRM 模式 */
} agg_inflight_t;

/**
 * @brief 链式转发队列与混合仲裁器实例（静态分配，零堆占用）。
 */
typedef struct
{
    uint16_t local_area_id;                                                    /* 本区域中继编号 */
    uint16_t dropped_expired_count;                                            /* 过期淘汰累计（模 65536 回绕） */
    uint16_t rejected_red_count;                                               /* 红区整批拒收累计（模回绕） */
    uint8_t q_head;                                                            /* 环形队列读指针（0..63） */
    uint8_t q_tail;                                                            /* 环形队列写指针（0..63） */
    uint8_t q_count;                                                           /* 环形队列当前记录数（0..64） */
    uint8_t next_batch_seq;                                                    /* 单调递增批次号（0..255 回绕） */
    uint8_t backoff_sf_rem;                                                    /* BUSY_HOLD 剩余退避超帧数 */
    bool tx_pace_warn;                                                         /* 下游黄区预警状态 */
    bool pace_skip_next;                                                       /* 黄区隔槽半速跳过标志 */
    agg_fwd_entry_t q_fwd[AGG_QFWD_CAPACITY];                                  /* 上游转发环形队列（768 B） */
    agg_inflight_t inflight;                                                   /* 当前在途聚合批次上下文 */
} agg_queue_arbiter_t;

/**
 * @brief 初始化链式转发队列与仲裁器实例。
 * @param arb           待初始化仲裁器指针。
 * @param local_area_id 本区域中继编号。
 * @return 参数合法且初始化成功返回 true，否则返回 false。
 */
bool agg_arbiter_init(agg_queue_arbiter_t *arb, uint16_t local_area_id);

/**
 * @brief 获取上游转发队列当前占用条数（0..64）。
 * @param arb 仲裁器指针；若为 NULL 则返回 0。
 * @return 当前队列占用条数。
 */
uint8_t agg_arbiter_qfwd_count(const agg_queue_arbiter_t *arb);

/**
 * @brief 获取上游转发队列当前剩余空槽数（0..64）。
 * @param arb 仲裁器指针；若为 NULL 则返回 0。
 * @return 当前队列剩余可用条数。
 */
uint8_t agg_arbiter_qfwd_free(const agg_queue_arbiter_t *arb);

/**
 * @brief 查询本机接收侧当前三态反压水位区。
 * @param arb 仲裁器指针；若为 NULL 则返回 PROTO_FLOW_BUSY_HOLD。
 * @return 绿区 OK（<40）、黄区 WARN_PACE（40..55）或红区 BUSY_HOLD（>=56）。
 */
proto_flow_ctrl_t agg_arbiter_flow_zone(const agg_queue_arbiter_t *arb);

/**
 * @brief 判断当前是否存在尚未确认的在途聚合批次。
 * @param arb 仲裁器指针；若为 NULL 则返回 false。
 * @return 存在未确认记录返回 true，否则返回 false。
 */
bool agg_arbiter_has_inflight(const agg_queue_arbiter_t *arb);

/**
 * @brief 获取当前在途批次剩余未确认的总记录条数（0..8）。
 * @param arb 仲裁器指针；若为 NULL 则返回 0。
 * @return 在途未确认记录总数。
 */
uint8_t agg_arbiter_inflight_count(const agg_queue_arbiter_t *arb);

/**
 * @brief 获取 BUSY_HOLD 剩余退避超帧数。
 * @param arb 仲裁器指针；若为 NULL 则返回 0。
 * @return 剩余退避超帧数。
 */
uint8_t agg_arbiter_backoff_rem_sf(const agg_queue_arbiter_t *arb);

/**
 * @brief 原子接收上游一批去重后新记录并返回三态流控码。
 * @note 当 m_new_count==0 时无条件返回 PROTO_FLOW_OK 防死锁；
 *       红区（occ>=56）或剩余空间不足时整批原子拒收（0 条入队）。
 * @param arb         仲裁器指针。
 * @param new_records 待入队记录数组指针（m_new_count==0 时可为 NULL）。
 * @param m_new_count 新记录条数。
 * @return 本次响应下游的 CHAIN_ACK 三态流控码。
 */
proto_flow_ctrl_t agg_arbiter_on_rx_batch(agg_queue_arbiter_t *arb,
                                          const proto_record_t *new_records,
                                          uint8_t m_new_count);

/**
 * @brief 准备下一待发送聚合帧（含混合配额、回填及 LRM 拆包）。
 * @note 若无待发数据则不消耗黄区跳过标志；LRM 模式下单帧上限为 4 条。
 * @param arb                 仲裁器指针。
 * @param local_mgr           本地 9 槽位管理器指针（可为 NULL）。
 * @param hop_dst             本跳接收中继编号。
 * @param sched_ver           排程表版本号（0..63）。
 * @param is_bypass           是否为旁路合并帧。
 * @param is_lrm              是否为 W_byp 5 kbps LRM 模式。
 * @param consume_pacing_slot 是否在黄区半速时消耗跳过槽位。
 * @param out_frame           输出聚合数据帧指针。
 * @return 成功生成待发帧返回 true，退避/空队列/限流跳过或参数非法返回 false。
 */
bool agg_arbiter_prepare_tx(agg_queue_arbiter_t *arb,
                            const intra_area_mgr_t *local_mgr,
                            uint16_t hop_dst,
                            uint8_t sched_ver,
                            bool is_bypass,
                            bool is_lrm,
                            bool consume_pacing_slot,
                            proto_agg_data_t *out_frame);

/**
 * @brief 处理下游链式确认帧 CHAIN_ACK 并按快照版本退役本地记录。
 * @note BUSY_HOLD 不退役任何条目并触发 1 超帧退避；
 *       LRM 拆包仅退役当前已发前导分段，保留剩余未确认条目。
 * @param arb               仲裁器指针。
 * @param local_mgr         本地 9 槽位管理器指针（可为 NULL）。
 * @param ack               已解码的 CHAIN_ACK 帧指针。
 * @param out_retired_local 输出本次实际退役本地槽位条数指针（可为 NULL）。
 * @return 确认匹配并已处理返回 true，否则返回 false。
 */
bool agg_arbiter_on_chain_ack(agg_queue_arbiter_t *arb,
                              intra_area_mgr_t *local_mgr,
                              const proto_chain_ack_t *ack,
                              uint8_t *out_retired_local);

/**
 * @brief 推进退避倒计时、转发队列与在途批次老化并淘汰 >=90 s 记录。
 * @note 若活跃在途发送段有记录过期淘汰，则清除 batch_seq_valid 以触发重编号。
 * @param arb       仲裁器指针。
 * @param delta_sec 本次推进秒数（无溢出防卫）。
 * @return 本轮从转发队列与在途批次合计淘汰的过期记录数。
 */
uint16_t agg_arbiter_tick(agg_queue_arbiter_t *arb, uint32_t delta_sec);

#endif                                                                         /* AGG_QUEUE_ARBITER_H */
