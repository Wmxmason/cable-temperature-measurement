#ifndef SCHED_CUTOVER_H
#define SCHED_CUTOVER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "proto_v3.h"
#include "time_wrap.h"

/*
 * V3.0 参数化宽间隔空间复用排班、C/U 双图邻域 RSSI 统计、持续旁路提前重算
 * 与两阶段原子排班热切换控制接口（Phase D Step 13）。
 * 约束：纯 C99、零动态堆分配、零浮点运算、无 TI-RTOS 头文件依赖。
 */

/* 空间复用因子、周期微槽与热切换协议常量。 */
#define SCHED_M_MIN                    3U                                      /* 空间复用因子最小值 */
#define SCHED_M_MAX                    6U                                      /* 空间复用因子最大值 */
#define SCHED_M_DEFAULT                6U                                      /* 默认 M=6（24 跳隔离） */
#define SCHED_SLOTS_PER_NORMAL_SF      30U                                     /* 常规超帧微槽数（P0..P29） */
#define SCHED_SLOTS_PER_WBYP_SF        24U                                     /* 含 W_byp 超帧常规微槽数 */
#define SCHED_SLOTS_PER_3SF            84U                                     /* 每 3 秒主干微槽数 */
#define SCHED_SLOTS_PER_CYCLE          840U                                    /* 每 30 秒主干微槽数 */
#define SCHED_READY_LEAD_SF            10U                                     /* SCHED_READY 截止提前量 */
#define SCHED_MIN_CUTOVER_LEAD_SF      15U                                     /* 热切换最小提前超帧数 */
#define SCHED_MAX_NEIGHBORS            8U                                      /* 邻域 RSSI 表最大条目数 */
#define SCHED_MAX_QUORUM_NODES         32U                                     /* 法定回执掩码最大节点数 */
#define SCHED_INVALID_PHASE            0xFFU                                   /* 无效微槽相位哨兵 */
#define SCHED_INVALID_CHANNEL          0xFFU                                   /* 无效射频信道哨兵 */
#define SCHED_WEAK_RSSI_THR_DEFAULT    ((int8_t)(-102))                        /* 弱干扰图 C 门限（dBm） */
#define SCHED_STRONG_RSSI_THR_DEFAULT  ((int8_t)(-90))                         /* 强通信图 U 门限（dBm） */
#define SCHED_NEIGHBOR_STALE_SEC       180U                                    /* 邻域老化清理周期（秒） */
#define SCHED_SRAM_BUDGET_BYTES        1400U                                   /* 模块静态 SRAM 预算上限 */

/**
 * @brief 两阶段排班热切换状态枚举。
 */
typedef enum
{
    SCHED_CUTOVER_IDLE = 0U,                                                   /* 稳态运行：仅 active 有效 */
    SCHED_CUTOVER_STAGED = 1U,                                                 /* 阶段 1：已挂装备表等待回执 */
    SCHED_CUTOVER_COMMITTED = 2U                                               /* 阶段 2：已提交待 act_sf 切换 */
} sched_cutover_state_t;

/**
 * @brief 排班提前重算触发原因枚举。
 */
typedef enum
{
    SCHED_RECOMPUTE_NONE = 0U,                                                 /* 无需重算 */
    SCHED_RECOMPUTE_BYPASS_60S = 1U,                                           /* 持续旁路达到 60 秒 */
    SCHED_RECOMPUTE_GRAPH_CHANGE = 2U                                          /* C/U 双图成员变化 */
} sched_recompute_reason_t;

/**
 * @brief 单微槽动作角色枚举。
 */
typedef enum
{
    SCHED_ROLE_IDLE = 0U,                                                      /* 空闲休眠/非本节点动作槽 */
    SCHED_ROLE_TX_PRIMARY = 1U,                                                /* 常规主路发射槽 */
    SCHED_ROLE_RX_UPSTREAM = 2U,                                               /* 上游主路接收槽 */
    SCHED_ROLE_TX_BYPASS_S1 = 3U,                                              /* S1 旁路发射槽（复用 B->C） */
    SCHED_ROLE_WBYP = 4U                                                       /* 旁路合并窗口 W_byp */
} sched_slot_role_t;

/**
 * @brief 单节点排班表结构体（活跃表 / 备表共用）。
 */
typedef struct
{
    uint16_t primary_dst;                                                      /* 主路下一跳目标编号 */
    uint16_t bypass_dst;                                                       /* S1 旁路目标编号 */
    uint8_t sched_ver;                                                         /* 排程表版本号（0..63） */
    uint8_t reuse_m;                                                           /* 空间复用因子（3..6） */
    uint8_t hop_index;                                                         /* 本节点发射跳索引 */
    uint8_t tx_phase;                                                          /* 主路发射相位（0..M-1） */
    uint8_t tx_channel;                                                        /* 主路发射信道（0..3） */
    uint8_t rx_phase;                                                          /* 上游接收相位（或 0xFF） */
    uint8_t rx_channel;                                                        /* 上游接收信道（或 0xFF） */
    uint8_t bypass_tx_phase;                                                   /* S1 旁路发射相位（或 0xFF） */
    uint8_t bypass_tx_channel;                                                 /* S1 旁路发射信道（或 0xFF） */
    bool has_rx_upstream;                                                      /* 是否存在上游主路发送方 */
    bool has_bypass_target;                                                    /* 是否配置 S1 旁路目标 */
    bool valid;                                                                /* 表项是否有效 */
} sched_table_t;

/**
 * @brief 邻域节点 RSSI 与 C/U 双图成员统计条目。
 */
typedef struct
{
    uint16_t neighbor_id;                                                      /* 邻域中继区域编号 */
    uint16_t age_sec;                                                          /* 距最近样本的秒数 */
    int32_t rssi_sum_dbm;                                                      /* 纯整数 RSSI 精确累加和 */
    uint16_t sample_count;                                                     /* 累计 RSSI 样本数 */
    uint8_t hop_distance;                                                      /* 相对本节点跳距估算 */
    int8_t avg_rssi_dbm;                                                       /* 整数平均 RSSI（dBm） */
    bool valid;                                                                /* 条目是否有效 */
    bool in_weak_c;                                                            /* 是否属于弱干扰图 C */
    bool in_strong_u;                                                          /* 是否属于强通信图 U */
} sched_neighbor_t;

/**
 * @brief 排班与热切换控制器实例（静态 SRAM <= 1400 字节）。
 */
typedef struct
{
    uint16_t self_area_id;                                                     /* 本节点区域编号 */
    int8_t weak_rssi_thr_dbm;                                                  /* 弱干扰图 C 门限（dBm） */
    int8_t strong_rssi_thr_dbm;                                                /* 强通信图 U 门限（dBm） */
    sched_cutover_state_t cutover_state;                                       /* 热切换状态机当前状态 */
    sched_recompute_reason_t recompute_reason;                                 /* 最近一次重算触发原因 */
    sched_table_t active;                                                      /* 当前生效活跃排班表 */
    sched_table_t backup;                                                      /* 挂装待激活备份排班表 */
    uint32_t act_sf;                                                           /* 备表计划激活超帧号 */
    uint32_t lease_until_sf;                                                   /* 当前活跃表许可截止超帧 */
    uint32_t backup_lease_until_sf;                                            /* 备表初始许可截止超帧 */
    uint32_t expected_ready_mask;                                              /* 法定回执目标节点掩码 */
    uint32_t received_ready_mask;                                              /* 已收 SCHED_READY 掩码 */
    bool lease_valid;                                                          /* 当前许可是否有效 */
    bool recompute_needed;                                                     /* 是否请求提前重算排班 */
    bool version_mismatch_muted;                                               /* 版本冲突硬静默标志 */
    bool is_quorum_coordinator;                                                /* 本机是否为法定回执协调者 */
    uint16_t cutover_commit_count;                                             /* 累计热切换生效次数 */
    uint16_t cutover_abort_count;                                              /* 累计热切换回滚次数 */
    sched_neighbor_t neighbors[SCHED_MAX_NEIGHBORS];                           /* 邻域双图统计表 */
} sched_cutover_ctrl_t;

/* -------------------- 纯排班数学与隔离验证（无状态） -------------------- */

/**
 * @brief 计算指定跳索引与空间复用因子的主干微槽相位。
 * @param hop_index 发射跳索引。
 * @param reuse_m   空间复用因子（3..6）。
 * @return 合法时返回 hop_index % reuse_m，否则返回 SCHED_INVALID_PHASE。
 */
uint8_t sched_hop_phase(uint8_t hop_index, uint8_t reuse_m);

/**
 * @brief 计算指定跳索引与空间复用因子的主干射频信道。
 * @note 公式 ((hop_index / reuse_m) + (hop_index % reuse_m)) % 4，
 *       保证同频同槽最小跳距精确等于 4 * reuse_m（M=6 时为 24 跳）。
 * @param hop_index 发射跳索引。
 * @param reuse_m   空间复用因子（3..6）。
 * @return 合法时返回信道编号（0..3），否则返回 SCHED_INVALID_CHANNEL。
 */
uint8_t sched_hop_channel(uint8_t hop_index, uint8_t reuse_m);

/**
 * @brief 将 (sf_idx, p_slot) 映射至 30 秒周期内常规主干全局微槽索引。
 * @param sf_idx          超帧序号。
 * @param p_slot          超帧内微槽号（0..29）。
 * @param out_global_slot 输出全局微槽索引（0..839）。
 * @return 落在常规主干微槽返回 true；落在 W_byp 或参数非法返回 false。
 */
bool sched_calc_global_slot(uint32_t sf_idx,
                            uint8_t p_slot,
                            uint16_t *out_global_slot);

/**
 * @brief 穷举验证给定空间复用因子与链长下的宽间隔隔离特性。
 * @note 校验任意相邻 3 跳相位互不相同，且同频同槽最小跳距满足：
 *       hop_count > 4 * reuse_m 时精确等于 4 * reuse_m；否则无同频同槽冲突。
 * @param reuse_m                空间复用因子（3..6）。
 * @param hop_count              待校验总跳数（>= 1）。
 * @param out_min_cochannel_dist 输出最小同频同槽跳距（无冲突时为 0xFF；可空）。
 * @return 满足宽间隔隔离返回 true，否则返回 false。
 */
bool sched_verify_isolation(uint8_t reuse_m,
                            uint8_t hop_count,
                            uint8_t *out_min_cochannel_dist);

/**
 * @brief 构建并校验单节点主路发射、上游接收与 S1 旁路发射排班表。
 * @param sched_ver         排程表版本号（0..63）。
 * @param reuse_m           空间复用因子（3..6）。
 * @param hop_index         本节点发射跳索引（为 0 时 has_rx_upstream 须为 false）。
 * @param has_rx_upstream   是否存在上游主路接收跳。
 * @param primary_dst       主路下一跳目标编号。
 * @param bypass_dst        S1 旁路目标编号。
 * @param has_bypass_target 是否配置 S1 旁路目标（为 true 时 hop_index < 255）。
 * @param out_table         输出排班表指针。
 * @return 参数合法且构建成功返回 true，否则返回 false。
 */
bool sched_build_node_table(uint8_t sched_ver,
                            uint8_t reuse_m,
                            uint8_t hop_index,
                            bool has_rx_upstream,
                            uint16_t primary_dst,
                            uint16_t bypass_dst,
                            bool has_bypass_target,
                            sched_table_t *out_table);

/**
 * @brief 查询指定 (sf_idx, p_slot) 下本节点的微槽角色与射频信道。
 * @note bypass_s1_active 为 true 时，原主路 TX 槽转为 IDLE，改在
 *       bypass_tx_phase 返回 SCHED_ROLE_TX_BYPASS_S1 与旁路信道。
 * @param table            节点排班表指针。
 * @param sf_idx           超帧序号。
 * @param p_slot           超帧内微槽号（0..29）。
 * @param bypass_s1_active 是否处于 S1 旁路激活态。
 * @param out_channel      输出射频信道指针（可空；IDLE/W_byp 为 0xFF）。
 * @return 微槽动作角色枚举值。
 */
sched_slot_role_t sched_query_slot_role(const sched_table_t *table,
                                        uint32_t sf_idx,
                                        uint8_t p_slot,
                                        bool bypass_s1_active,
                                        uint8_t *out_channel);

/* -------------------- 控制器初始化与 C/U 双图统计 -------------------- */

/**
 * @brief 初始化排班与热切换控制器实例。
 * @param ctrl                   控制器实例指针。
 * @param self_area_id           本节点区域编号。
 * @param weak_rssi_thr_dbm      弱干扰图 C 门限（dBm，须 <= 强门限）。
 * @param strong_rssi_thr_dbm    强通信图 U 门限（dBm）。
 * @param initial_table          初始活跃排班表（须有效）。
 * @param initial_lease_until_sf 初始许可截止超帧（含该帧）。
 * @return 参数合法且初始化成功返回 true，否则返回 false。
 */
bool sched_ctrl_init(sched_cutover_ctrl_t *ctrl,
                     uint16_t self_area_id,
                     int8_t weak_rssi_thr_dbm,
                     int8_t strong_rssi_thr_dbm,
                     const sched_table_t *initial_table,
                     uint32_t initial_lease_until_sf);

/**
 * @brief 记录一条邻域中继 RSSI 样本并更新 C/U 双图成员状态。
 * @note 若本次样本导致弱干扰图 C 或强通信图 U 成员变化（含淘汰已入图旧项），
 *       置 recompute_needed = true 且原因设为 SCHED_RECOMPUTE_GRAPH_CHANGE。
 * @param ctrl         控制器实例指针。
 * @param neighbor_id  邻域区域编号（不得等于本机编号）。
 * @param hop_distance 相对本节点的跳距估算。
 * @param rssi_dbm     本次实测 RSSI（dBm）。
 * @return 参数合法且记录成功返回 true，否则返回 false。
 */
bool sched_ctrl_record_neighbor_rssi(sched_cutover_ctrl_t *ctrl,
                                     uint16_t neighbor_id,
                                     uint8_t hop_distance,
                                     int8_t rssi_dbm);

/**
 * @brief 根据弱干扰图 C 中最大跳距推荐空间复用因子 M。
 * @note <=1 -> 3，2 -> 4，3 -> 5，>=4 -> 6；C 为空时返回 SCHED_M_DEFAULT。
 * @param ctrl 控制器实例指针。
 * @return 推荐空间复用因子（3..6）。
 */
uint8_t sched_ctrl_recommend_reuse_m(const sched_cutover_ctrl_t *ctrl);

/**
 * @brief 通知持续旁路状态以触发提前排班重算。
 * @param ctrl          控制器实例指针。
 * @param sustained_60s 持续旁路是否已达到 60 秒。
 */
void sched_ctrl_on_bypass_sustained(sched_cutover_ctrl_t *ctrl,
                                    bool sustained_60s);

/**
 * @brief 清除提前排班重算标志及原因。
 * @param ctrl 控制器实例指针。
 */
void sched_ctrl_clear_recompute_flag(sched_cutover_ctrl_t *ctrl);

/**
 * @brief 推进邻域表老化计时并清理过期条目。
 * @note 条目老化 >= SCHED_NEIGHBOR_STALE_SEC 后被清除；若该条目属于 C 或 U，
 *       同步置 recompute_needed = true 且原因设为 SCHED_RECOMPUTE_GRAPH_CHANGE。
 * @param ctrl      控制器实例指针。
 * @param delta_sec 经过秒数。
 */
void sched_ctrl_neighbor_tick(sched_cutover_ctrl_t *ctrl, uint32_t delta_sec);

/* -------------------- 两阶段原子排班热切换与限时许可 -------------------- */

/**
 * @brief 阶段 1（协调者）：挂装备份排班表并立即截断旧表越界许可。
 * @note 仅允许在 IDLE 态挂装；要求备表版本号与当前活跃表不同、
 *       act_sf - now_sf >= 15、backup_lease_until_sf >= act_sf 且掩码非零。
 *       成功时置 is_quorum_coordinator = true；若旧表许可截止 >= act_sf，
 *       立即截断至 act_sf - 1。
 * @param ctrl                  控制器实例指针。
 * @param backup_table          待挂装备份排班表。
 * @param now_sf                当前超帧序号。
 * @param act_sf                备表计划激活超帧序号。
 * @param backup_lease_until_sf 备表生效后的初始许可截止超帧。
 * @param expected_ready_mask   法定回执目标节点位掩码（非零）。
 * @return 参数合法且挂装成功返回 true，否则返回 false。
 */
bool sched_ctrl_stage_backup(sched_cutover_ctrl_t *ctrl,
                             const sched_table_t *backup_table,
                             uint32_t now_sf,
                             uint32_t act_sf,
                             uint32_t backup_lease_until_sf,
                             uint32_t expected_ready_mask);

/**
 * @brief 阶段 1（非协调者）：挂装备份排班表并等待协调者 Phase 2 提交。
 * @note 仅允许在 IDLE 态挂装；要求备表版本号与当前活跃表不同、
 *       act_sf - now_sf >= 15 且 backup_lease_until_sf >= act_sf。
 *       成功时置 is_quorum_coordinator = false、掩码为 0；若旧表许可截止
 *       >= act_sf，立即截断至 act_sf - 1。
 * @param ctrl                  控制器实例指针。
 * @param backup_table          待挂装备份排班表。
 * @param now_sf                当前超帧序号。
 * @param act_sf                备表计划激活超帧序号。
 * @param backup_lease_until_sf 备表生效后的初始许可截止超帧。
 * @return 参数合法且挂装成功返回 true，否则返回 false。
 */
bool sched_ctrl_stage_follower_backup(sched_cutover_ctrl_t *ctrl,
                                      const sched_table_t *backup_table,
                                      uint32_t now_sf,
                                      uint32_t act_sf,
                                      uint32_t backup_lease_until_sf);

/**
 * @brief 处理来自节点 node_bit 的 SCHED_READY 法定回执（仅协调者）。
 * @note 仅在 is_quorum_coordinator == true、STAGED 态、node_bit < 32、
 *       backup_ver 匹配且 now_sf < act_sf - SCHED_READY_LEAD_SF 时接受。
 *       集齐掩码后自动升级至 COMMITTED 并再次确保旧表许可不超过 act_sf - 1。
 * @param ctrl       控制器实例指针。
 * @param node_bit   回执节点位索引（0..31）。
 * @param backup_ver 回执确认的备表版本号。
 * @param now_sf     当前超帧序号。
 * @return 已完成提交（处于 COMMITTED 态）返回 true，否则返回 false。
 */
bool sched_ctrl_on_sched_ready(sched_cutover_ctrl_t *ctrl,
                               uint8_t node_bit,
                               uint8_t backup_ver,
                               uint32_t now_sf);

/**
 * @brief 非协调者节点在收到 Phase 2 提交指令后提交已挂装备表。
 * @note 仅在 is_quorum_coordinator == false、STAGED 态、backup_ver 匹配且
 *       now_sf < act_sf 时生效，同时确保旧表许可不超过 act_sf - 1。
 * @param ctrl       控制器实例指针。
 * @param backup_ver 待提交的备表版本号。
 * @param now_sf     当前超帧序号。
 * @return 提交成功返回 true，否则返回 false。
 */
bool sched_ctrl_commit_backup(sched_cutover_ctrl_t *ctrl,
                              uint8_t backup_ver,
                              uint32_t now_sf);

/**
 * @brief 为当前活跃排班表续租限时发射许可（含单调保护）。
 * @note 仅匹配 active.sched_ver 时生效；非 IDLE 态强行钳位至 <= act_sf - 1。
 *       当既有许可有效且未硬静默时，仅当新租约 >= 当前租约才更新（防乱序
 *       旧租约倒退）；被吊销或静默态下直接写入并恢复发射许可。
 * @param ctrl               控制器实例指针。
 * @param sched_ver          目标续租版本号。
 * @param new_lease_until_sf 期望新许可截止超帧（含该帧）。
 * @return 续租受理成功返回 true，否则返回 false。
 */
bool sched_ctrl_renew_lease(sched_cutover_ctrl_t *ctrl,
                            uint8_t sched_ver,
                            uint32_t new_lease_until_sf);

/**
 * @brief 按当前超帧推进两阶段热切换状态机。
 * @note STAGED 态下：协调者于 act_sf - 10 未集齐回执则回滚；非协调者保留
 *       整个 [act_sf - 10, act_sf - 1] 接收窗口，到达 act_sf 仍未提交则回滚。
 *       COMMITTED 态下到达 act_sf 原子切换至 backup 并返回 true，
 *       提示调用方同步刷新 bypass_fsm_set_targets()。
 * @param ctrl   控制器实例指针。
 * @param now_sf 当前超帧序号。
 * @return 本次推进完成活跃表原子切换返回 true，否则返回 false。
 */
bool sched_ctrl_step_sf(sched_cutover_ctrl_t *ctrl, uint32_t now_sf);

/**
 * @brief 判断当前超帧是否允许发射并输出合法排班版本号。
 * @note 许可失效或检测到版本冲突时返回 false（硬静默）。
 * @param ctrl          控制器实例指针。
 * @param now_sf        当前超帧序号。
 * @param out_sched_ver 输出当前活跃排班版本号（可空）。
 * @return 允许发射返回 true，否则返回 false。
 */
bool sched_ctrl_tx_permitted(const sched_cutover_ctrl_t *ctrl,
                             uint32_t now_sf,
                             uint8_t *out_sched_ver);

/**
 * @brief 校验接收到的他节点排班版本号以防双版本混发。
 * @note 若与本地 active.sched_ver 不一致，立即吊销本地许可并置硬静默标志。
 * @param ctrl         控制器实例指针。
 * @param rx_sched_ver 接收帧携带的排班版本号。
 * @return 版本一致返回 true；不一致或参数非法返回 false。
 */
bool sched_ctrl_on_rx_sched_ver(sched_cutover_ctrl_t *ctrl,
                                uint8_t rx_sched_ver);

#endif                                                                         /* SCHED_CUTOVER_H */
