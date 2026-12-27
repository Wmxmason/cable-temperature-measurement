#ifndef BYPASS_DEDUP_FSM_H
#define BYPASS_DEDUP_FSM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "proto_v3.h"

/*
 * V3.0 单跳故障快速旁路、LBT 降级、四重非对称迟滞回切与两阶段双层幂等去重引擎。
 * 约束：纯 C99、零动态堆分配、零浮点运算、零 TI-RTOS 依赖、低耦合（不依赖
 * agg_queue_arbiter.h），静态 SRAM 预算上限 BYPASS_SRAM_BUDGET_BYTES（650 B）。
 */

#define BYPASS_FAIL_THRESHOLD          3U                                      /* 主路连续缺物理 ACK 旁路门槛 */
#define BYPASS_S1_FAIL_THRESHOLD       3U                                      /* S1 50k 连续失败降级门槛 */
#define BYPASS_PROBE_INTERVAL_SEC      10U                                     /* 旁路期主路探测间隔（秒） */
#define BYPASS_SWITCHBACK_PROBES       3U                                      /* 回切所需连续探测 ACK 数 */
#define BYPASS_SWITCHBACK_RSSI_MARGIN  5                                       /* 回切双向 RSSI 迟滞裕量（dB） */
#define BYPASS_MIN_DWELL_SEC           30U                                     /* 旁路最短驻留时长（秒） */
#define BYPASS_SWITCHBACK_COOLDOWN_SEC 60U                                     /* 回切后防乒乓冷却时长（秒） */
#define BYPASS_SUSTAINED_RECOMPUTE_SEC 60U                                     /* 持续旁路触发重算阈值（秒） */
#define BYPASS_DEDUP_RING_SIZE         32U                                     /* 跨跳滑窗去重环容量（条） */
#define BYPASS_MAX_SRC_TRACK           8U                                      /* 直连上游源跟踪表容量（项） */
#define BYPASS_SRAM_BUDGET_BYTES       650U                                    /* 模块静态 SRAM 预算上限（B） */

/**
 * @brief 单跳链路发射状态枚举。
 */
typedef enum
{
    BYPASS_TX_NORMAL = 0U,                                                     /* 常规主路 50 kbps */
    BYPASS_TX_S1_50K = 1U,                                                     /* S1 快速旁路 50 kbps */
    BYPASS_TX_WBYP_LRM = 2U                                                    /* W_byp 降级旁路 5 kbps LRM */
} bypass_tx_state_t;

/**
 * @brief 第二层跨跳滑窗去重键（严格 6 字节）。
 */
typedef struct
{
    uint16_t area_id;                                                          /* 区域中继编号 */
    uint16_t sensor_id;                                                        /* 传感器节点编号 */
    uint16_t seq12;                                                            /* 12 位循环序号（0..4095） */
} bypass_dedup_entry_t;

/**
 * @brief 第一层直连上游批次序号跟踪项（严格 4 字节）。
 */
typedef struct
{
    uint16_t hop_src;                                                          /* 直连上游中继编号 */
    uint8_t last_batch_seq;                                                    /* 最近已提交的批次序号 */
    bool valid;                                                                /* 跟踪项有效标志 */
} bypass_src_track_t;

/**
 * @brief 旁路切换与双层去重状态机实例（目标 <= BYPASS_SRAM_BUDGET_BYTES）。
 */
typedef struct
{
    bypass_tx_state_t tx_state;                                                /* 当前链路发射状态 */
    uint16_t primary_dst;                                                      /* 常规下一跳 B 编号 */
    uint16_t bypass_dst;                                                       /* 旁路下一跳 C 编号 */
    uint16_t bypass_dwell_sec;                                                 /* 当前旁路持续驻留秒数 */
    uint16_t probe_timer_sec;                                                  /* 距上次探测经过秒数 */
    uint16_t switchback_cooldown_sec;                                          /* 回切冷却剩余秒数（60..0） */
    uint16_t bypass_enter_count;                                               /* 累计切入旁路次数 */
    uint16_t switchback_count;                                                 /* 累计回切主路次数 */
    uint16_t l1_dup_count;                                                     /* 累计 Layer 1 重复批次计数 */
    uint16_t l2_dup_count;                                                     /* 累计 Layer 2 重复记录计数 */
    bypass_src_track_t src_table[BYPASS_MAX_SRC_TRACK];                        /* 直连上游跟踪表（32 B） */
    bypass_dedup_entry_t dedup_ring[BYPASS_DEDUP_RING_SIZE];                   /* 跨跳滑窗去重环（192 B） */
    bool has_bypass_target;                                                    /* 是否存在有效旁路跳 C */
    bool switchback_pending;                                                   /* 条件齐备但等待在途排空 */
    int8_t strong_rssi_thr_dbm;                                                /* 强链路 RSSI 门限（dBm） */
    uint8_t link_fail_count;                                                   /* 主路连续缺物理 ACK 计数 */
    uint8_t s1_fail_count;                                                     /* S1 50k 连续缺物理 ACK 计数 */
    uint8_t probe_consec_ok;                                                   /* 连续 LINK_PROBE 成功计数 */
    uint8_t probe_hist_idx;                                                    /* 探测 RSSI 历史环游标 */
    int8_t probe_fwd_rssi[BYPASS_SWITCHBACK_PROBES];                           /* 最近 3 次前向 RSSI（dBm） */
    int8_t probe_rev_rssi[BYPASS_SWITCHBACK_PROBES];                           /* 最近 3 次反向 RSSI（dBm） */
    uint8_t src_rr_idx;                                                        /* 上游跟踪表轮转淘汰游标 */
    uint8_t dedup_write_idx;                                                   /* 去重环写入游标 */
    uint8_t dedup_count;                                                       /* 去重环当前有效项数 */
} bypass_dedup_fsm_t;

/**
 * @brief 初始化旁路与双层去重状态机。
 * @param fsm                 状态机实例指针。
 * @param primary_dst         常规主路下一跳 B 编号。
 * @param bypass_dst          旁路下一跳 C 编号。
 * @param has_bypass_target   是否存在有效旁路目标（如紧邻汇聚根时为 false）。
 * @param strong_rssi_thr_dbm 强链路 RSSI 门限（dBm，如 -90）。
 * @return 参数合法返回 true，fsm 为 NULL 返回 false。
 */
bool bypass_fsm_init(bypass_dedup_fsm_t *fsm,
                     uint16_t primary_dst,
                     uint16_t bypass_dst,
                     bool has_bypass_target,
                     int8_t strong_rssi_thr_dbm);

/**
 * @brief 排班切换时更新主路与旁路下一跳目标。
 * @note 1) 主路变更时重置为 BYPASS_TX_NORMAL 并清零探测/失败/冷却状态；
 *       2) 主路不变且旁路态下置 has_bypass_target=false 时退回主路并保留冷却；
 *       3) 主路不变且旁路态下仅更换 bypass_dst 时复位至 S1_50K 并清 s1_fail_count，
 *          保留驻留时长、探测计时与对主路的探测进度；
 *       4) 三参数均未变化时完全幂等；
 *       5) 任何目标切换均保留 src_table 与 dedup_ring 双层去重历史。
 * @param fsm               状态机实例指针。
 * @param primary_dst       新的常规下一跳 B 编号。
 * @param bypass_dst        新的旁路下一跳 C 编号。
 * @param has_bypass_target 是否存在有效旁路目标。
 */
void bypass_fsm_set_targets(bypass_dedup_fsm_t *fsm,
                            uint16_t primary_dst,
                            uint16_t bypass_dst,
                            bool has_bypass_target);

/**
 * @brief 查询当前链路发射状态。
 * @param fsm 状态机实例指针。
 * @return 当前状态；fsm 为 NULL 返回 BYPASS_TX_NORMAL。
 */
bypass_tx_state_t bypass_fsm_tx_state(const bypass_dedup_fsm_t *fsm);

/**
 * @brief 判断当前是否处于旁路发射状态（S1 50k 或 W_byp LRM）。
 * @param fsm 状态机实例指针。
 * @return 旁路激活返回 true，否则返回 false。
 */
bool bypass_fsm_is_bypass_active(const bypass_dedup_fsm_t *fsm);

/**
 * @brief 判断当前是否须使用 W_byp 5 kbps LRM 调制。
 * @param fsm 状态机实例指针。
 * @return 处于 BYPASS_TX_WBYP_LRM 返回 true，否则返回 false。
 */
bool bypass_fsm_use_lrm(const bypass_dedup_fsm_t *fsm);

/**
 * @brief 获取当前有效发送目标编号。
 * @param fsm 状态机实例指针。
 * @return 主路返回 primary_dst，旁路返回 bypass_dst；fsm 为 NULL 返回 0。
 */
uint16_t bypass_fsm_active_dst(const bypass_dedup_fsm_t *fsm);

/**
 * @brief 判断旁路驻留是否达到 60 s（供 Step 13 触发提前重算排班）。
 * @param fsm 状态机实例指针。
 * @return 旁路激活且驻留 >= BYPASS_SUSTAINED_RECOMPUTE_SEC 返回 true。
 */
bool bypass_fsm_sustained_60s(const bypass_dedup_fsm_t *fsm);

/**
 * @brief 判断旁路期主路探测定时器是否到期（>= 10 s）。
 * @param fsm 状态机实例指针。
 * @return 旁路激活且探测计时 >= BYPASS_PROBE_INTERVAL_SEC 返回 true。
 */
bool bypass_fsm_probe_due(const bypass_dedup_fsm_t *fsm);

/**
 * @brief 收到有效物理 CHAIN_ACK 时更新失败计数。
 * @note OK / WARN_PACE / BUSY_HOLD 全部强制清零 link_fail_count 与 s1_fail_count，
 *       防止下游拥塞反压误触发旁路；非法 flow_ctrl 值将被忽略。
 * @param fsm       状态机实例指针。
 * @param flow_ctrl CHAIN_ACK 流控码。
 */
void bypass_fsm_on_tx_ack(bypass_dedup_fsm_t *fsm,
                          proto_flow_ctrl_t flow_ctrl);

/**
 * @brief 缺失物理 CHAIN_ACK 时推进单跳故障状态机。
 * @note 主路连续 3 次超时且存在旁路目标时切入 BYPASS_TX_S1_50K；
 *       S1 50k 连续 3 次超时时降级至 BYPASS_TX_WBYP_LRM。
 * @param fsm 状态机实例指针。
 * @return 状态发生切换返回 true，否则返回 false。
 */
bool bypass_fsm_on_tx_timeout(bypass_dedup_fsm_t *fsm);

/**
 * @brief S1 50k 执行 CMD_PROP_CS 检测到信道忙时立即降级至 W_byp LRM。
 * @note 模拟半死 B 正在发送 B->C 导致的同频冲突。
 * @param fsm 状态机实例指针。
 * @return 从 BYPASS_TX_S1_50K 切入 BYPASS_TX_WBYP_LRM 返回 true，否则返回 false。
 */
bool bypass_fsm_on_s1_lbt_busy(bypass_dedup_fsm_t *fsm);

/**
 * @brief 收到主路 LINK_PROBE 回复时更新双向 RSSI 并尝试四重迟滞回切。
 * @param fsm          状态机实例指针。
 * @param rssi_fwd_dbm 前向 RSSI（来自 B 回复，dBm）。
 * @param rssi_rev_dbm 反向 RSSI（A 本地实测，dBm）。
 * @param has_inflight 当前是否仍有在途待确认批次。
 * @return 立刻完成回切至 BYPASS_TX_NORMAL 返回 true，否则返回 false。
 */
bool bypass_fsm_on_link_probe_reply(bypass_dedup_fsm_t *fsm,
                                    int8_t rssi_fwd_dbm,
                                    int8_t rssi_rev_dbm,
                                    bool has_inflight);

/**
 * @brief 主路 LINK_PROBE 超时时清零连续探测计数与挂起回切标志。
 * @param fsm 状态机实例指针。
 */
void bypass_fsm_on_link_probe_timeout(bypass_dedup_fsm_t *fsm);

/**
 * @brief 检查并执行挂起的四重迟滞回切（供在途排空或 tick 后调用）。
 * @param fsm          状态机实例指针。
 * @param has_inflight 当前是否仍有在途待确认批次。
 * @return 完成回切至 BYPASS_TX_NORMAL 返回 true，否则返回 false。
 */
bool bypass_fsm_try_switchback(bypass_dedup_fsm_t *fsm, bool has_inflight);

/**
 * @brief 推进模块秒级定时器（全部饱和防溢出）。
 * @param fsm       状态机实例指针。
 * @param delta_sec 经过的秒数。
 */
void bypass_fsm_tick(bypass_dedup_fsm_t *fsm, uint32_t delta_sec);

/**
 * @brief 两阶段去重第一阶段（只读）：过滤重复批次与跨跳/批内重复记录。
 * @note 绝不修改去重表与统计计数，确保下游红区 BUSY_HOLD 拒收时不污染状态。
 * @param fsm             状态机实例指针。
 * @param frame           已通过 CRC 校验的 AGG_DATA 帧。
 * @param out_new_records 输出新记录数组（容量至少 PROTO_AGG_MAX_RECORDS_50K）。
 * @param out_new_count   输出新记录条数（Layer 1 命中时为 0）。
 * @param out_batch_dup   可选输出：Layer 1 整批重复命中标志（可为 NULL）。
 * @return 参数合法且过滤完成返回 true，否则返回 false。
 */
bool bypass_dedup_filter_rx(const bypass_dedup_fsm_t *fsm,
                            const proto_agg_data_t *frame,
                            proto_record_t *out_new_records,
                            uint8_t *out_new_count,
                            bool *out_batch_dup);

/**
 * @brief 两阶段去重第二阶段（原子提交）：写入 Layer 1/Layer 2 与重复统计。
 * @note 仅当 AggQueue_Arbiter 非 BUSY_HOLD 接受该批次后方可调用。
 * @param fsm              状态机实例指针。
 * @param frame            已接收的 AGG_DATA 帧。
 * @param accepted_records 本批实际接受的新记录数组（accepted_count==0 可 NULL）。
 * @param accepted_count   本批实际接受的新记录条数（<= frame->record_count）。
 * @return 参数合法且提交完成返回 true，否则返回 false。
 */
bool bypass_dedup_commit_rx(bypass_dedup_fsm_t *fsm,
                            const proto_agg_data_t *frame,
                            const proto_record_t *accepted_records,
                            uint8_t accepted_count);

#endif                                                                         /* BYPASS_DEDUP_FSM_H */
