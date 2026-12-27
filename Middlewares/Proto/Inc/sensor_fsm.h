#ifndef SENSOR_FSM_H
#define SENSOR_FSM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "proto_v3.h"

/*
 * V3.0 传感器纯 C 状态机接口。
 * 约束：零动态堆分配、硬件无关；所有 32 位 4 MHz RAT 时间戳比较须在实现中
 * 使用 time_wrap.h 的回绕安全宏，禁止直接算术大小比较。
 */

/* V3.0 冻结时序与冷启动供能门限常量（4 MHz RAT，1 tick = 0.25 us）。 */
#define SENSOR_RAT_TICKS_PER_MS       4000U                                    /* 每毫秒 RAT tick 数 */
#define SENSOR_SUPERFRAME_TICKS       4000000U                                 /* 单超帧时长（1,000.00 ms） */
#define SENSOR_CYCLE_TICKS            120000000U                               /* 采集周期时长（30,000.00 ms） */
#define SENSOR_L1_TX_OFFSET_TICKS     136000U                                  /* L1 发送偏移（+34.00 ms） */
#define SENSOR_L2_TX_OFFSET_TICKS     276000U                                  /* L2 发送偏移（+69.00 ms） */
#define SENSOR_VIN_MIN_UV_DEFAULT     4500000U                                 /* 冷启动 RF 准入电压（4.5 V） */
#define SENSOR_SNIFF_WIN_QUARTER_MS   250U                                     /* 四分之一嗅探窗（0.58 mJ） */
#define SENSOR_SNIFF_WIN_HALF_MS      500U                                     /* 二分之一嗅探窗（1.15 mJ） */
#define SENSOR_RECHARGE_SLEEP_TICKS   40000000U                                /* 分段间补能休眠（10 s） */
#define SENSOR_MAX_MISSED_ROUNDS      3U                                       /* 连续失联重入网阈值（3 轮） */
#define SENSOR_TX_BUF_MAX             16U                                      /* 发送帧缓冲上限（字节） */
#define SENSOR_L0_BCN_SFD_OFFSET_TICKS 36160U                                  /* L0 信标 SFD 偏移（+9.04 ms） */
#define SENSOR_L2_RX_WINDOW_MS         12U                                     /* 同槽监听窗（JOIN_RSP/S_ACK） */
#define SENSOR_JOIN_MAX_ATTEMPTS       3U                                      /* 放弃前最大 L2 入网尝试次数 */
#define SENSOR_STEADY_MIN_UV           3200000U                                /* 稳态 L1/L2 发送欠压门限（3.2 V） */
#define SENSOR_DRIFT_UPDATE_MAX_ERR    16000                                   /* 频偏更新最大相偏（4.00 ms） */
#define SENSOR_DRIFT_CLAMP_TICKS       24000                                   /* 频偏限幅（+-200 ppm / 30 s） */
#define SENSOR_SNIFF_OVERLAP_MS        15U                                     /* 分段嗅探边界重叠（>10.88 ms） */
#define SENSOR_BCN_MAX_AGE_MS          180000U                                 /* 候选信标最大有效期（180 s） */

/**
 * @brief V3.0 传感器节点主状态枚举。
 */
typedef enum
{
    SENSOR_FSM_CHARGE_WAIT = 0U,                                               /* 等待供电达标或分段补能休眠 */
    SENSOR_FSM_SCAN_BCN = 1U,                                                  /* 分段低占空比嗅探 AREA_BCN */
    SENSOR_FSM_JOINING = 2U,                                                   /* 在目标中继 L2 发送 JOIN_REQ */
    SENSOR_FSM_STEADY_L1 = 3U,                                                 /* 稳态每 30 s L1 上报并闭环跟踪 */
    SENSOR_FSM_RETRY_L2 = 4U                                                   /* 确定性 L2（+1/+2 超帧）重传 */
} sensor_fsm_state_t;

/**
 * @brief 状态机向驱动层返回的动作类型枚举。
 */
typedef enum
{
    SENSOR_ACT_SLEEP = 0U,                                                     /* 释放射频并 Standby 至唤醒时刻 */
    SENSOR_ACT_SNIFF_BCN = 1U,                                                 /* 切信道并嗅探信标窗口 */
    SENSOR_ACT_TX_JOIN_REQ = 2U,                                               /* 发送 JOIN_REQ 并同槽监听响应 */
    SENSOR_ACT_SAMPLE_AND_TX_DATA = 3U                                         /* 按需采样后发送 S_DATA 并听 ACK */
} sensor_fsm_action_type_t;

/**
 * @brief 已确认的区域中继配对绑定信息（可持久化至 NVS）。
 */
typedef struct
{
    uint16_t area_id;                                                          /* 配对区域中继编号 */
    uint8_t slot_id;                                                           /* 分配槽位号（0..8） */
    uint8_t sf_nom;                                                            /* 标称 L1 上报超帧（0..29） */
    uint8_t local_ch;                                                          /* 分配区内射频信道（0..3） */
    bool valid;                                                                /* 绑定记录有效标志 */
} sensor_binding_t;

/**
 * @brief 传感器状态机静态配置参数。
 */
typedef struct
{
    uint16_t sensor_id;                                                        /* 传感器自身节点编号 */
    uint32_t vin_min_uv;                                                       /* 冷启动 RF 准入电压（uV） */
    uint32_t steady_min_uv;                                                    /* 稳态 L1/L2 欠压门限（uV） */
    uint16_t sniff_window_ms;                                                  /* 分段嗅探窗宽（250 或 500 ms） */
    uint8_t max_missed_rounds;                                                 /* 连续失联触发重扫轮数（>=1） */
} sensor_fsm_config_t;

/**
 * @brief 状态机单步输出给硬件执行层的动作描述符。
 */
typedef struct
{
    sensor_fsm_action_type_t type;                                             /* 动作类型 */
    uint8_t channel;                                                           /* 目标射频信道（0..3） */
    uint32_t wake_rat_tick;                                                    /* 目标唤醒 RAT 时间戳 */
    uint16_t rx_window_ms;                                                     /* 接收/嗅探窗口时长（ms） */
    bool need_sample;                                                          /* true=新采样，false=复用缓存 */
    uint8_t tx_buf[SENSOR_TX_BUF_MAX];                                         /* 待发送线协议帧字节 */
    uint8_t tx_len;                                                            /* 待发送字节数 */
} sensor_fsm_action_t;

/**
 * @brief 扫描阶段记录的最强候选区域中继信标。
 */
typedef struct
{
    bool valid;                                                                /* 候选记录有效标志 */
    uint16_t area_id;                                                          /* 候选区域中继编号 */
    uint16_t sf_idx_epoch;                                                     /* 捕获时超帧序号/纪元 */
    uint8_t channel;                                                           /* 捕获信标所在信道（0..3） */
    uint8_t free_l2_offset;                                                    /* 下一空闲 L2 超帧偏移 */
    int8_t rssi_dbm;                                                           /* 接收 RSSI（dBm） */
    uint32_t rx_sfd_rat_tick;                                                  /* 信标 SFD 捕获 RAT 时间戳 */
} sensor_bcn_candidate_t;

/**
 * @brief 传感器状态机实例上下文（静态分配，零堆占用）。
 */
typedef struct
{
    sensor_fsm_config_t cfg;                                                   /* 静态配置副本 */
    sensor_fsm_state_t state;                                                  /* 当前状态 */
    sensor_binding_t binding;                                                  /* 当前配对绑定 */
    sensor_bcn_candidate_t best_bcn;                                           /* 本轮最强候选信标 */
    uint8_t scan_ch_idx;                                                       /* 当前扫描信道索引（0..3） */
    uint8_t scan_seg_idx;                                                      /* 当前信道分段索引 */
    uint8_t scan_segments_per_ch;                                              /* 单信道分段总数（1000/win） */
    uint8_t join_attempts;                                                     /* 当前入网尝试计数 */
    uint8_t l2_retry_attempt;                                                  /* 当前 L2 重传次数（0..2） */
    uint8_t missed_rounds;                                                     /* 连续失联周期轮数 */
    uint16_t seq12;                                                            /* 12 位循环序号（0..4095） */
    int16_t cached_temp_centi_c;                                               /* 缓存温度（0.01 C/LSB） */
    uint16_t cached_hum_centi_pct;                                             /* 缓存湿度（0.01 %RH/LSB） */
    bool has_cached_sample;                                                    /* 缓存测量值有效标志 */
    bool recharge_pending;                                                     /* 分段间补能休眠待执行标志 */
    bool rejoin_pending;                                                       /* 待发送重入网标志（is_rejoin） */
    bool phase_locked;                                                         /* 相位已锁定且允许积分更新标志 */
    uint32_t best_bcn_age_ms;                                                  /* 候选信标累计年龄（ms，饱和） */
    uint32_t best_bcn_last_tick;                                               /* 上次更新信标年龄的 RAT 时刻 */
    uint32_t next_wake_tick;                                                   /* 下一次计划唤醒 RAT 时刻 */
    uint32_t nominal_l1_sf_anchor_tick;                                        /* 标称 L1 超帧锚点 RAT 时刻 */
    int32_t drift_ticks_per_cycle;                                             /* 晶振频偏估计（ticks/30 s） */
} sensor_fsm_t;

/**
 * @brief 使用 V3.0 冻结默认参数初始化传感器状态机配置。
 * @param cfg       待初始化配置指针；若为 NULL 则直接返回。
 * @param sensor_id 传感器节点编号。
 */
void sensor_fsm_config_init(sensor_fsm_config_t *cfg, uint16_t sensor_id);

/**
 * @brief 校验配置并初始化传感器状态机实例至 CHARGE_WAIT 状态。
 * @note 仅允许 sniff_window_ms 为 250 ms 或 500 ms，且 max_missed_rounds >= 1。
 * @param fsm          待初始化状态机实例指针。
 * @param cfg          静态配置指针。
 * @param now_rat_tick 当前 4 MHz RAT 时间戳。
 * @return 参数合法且初始化成功返回 true，否则返回 false。
 */
bool sensor_fsm_init(sensor_fsm_t *fsm,
                     const sensor_fsm_config_t *cfg,
                     uint32_t now_rat_tick);

/**
 * @brief 从持久化存储恢复合法的区域中继绑定并直接进入 STEADY_L1。
 * @note 会校验 slot_id < 9、sf_nom 与 local_ch 与 proto_v3 调度公式一致。
 * @param fsm          状态机实例指针。
 * @param binding      待恢复的绑定信息指针。
 * @param now_rat_tick 当前 4 MHz RAT 时间戳（首次稳态唤醒时刻）。
 * @return 绑定合法且恢复成功返回 true，否则返回 false 且不修改状态机。
 */
bool sensor_fsm_restore_binding(sensor_fsm_t *fsm,
                                const sensor_binding_t *binding,
                                uint32_t now_rat_tick);

/**
 * @brief 获取传感器状态机当前状态。
 * @param fsm 状态机实例指针；若为 NULL 则安全返回 SENSOR_FSM_CHARGE_WAIT。
 * @return 当前状态枚举值。
 */
sensor_fsm_state_t sensor_fsm_get_state(const sensor_fsm_t *fsm);

/**
 * @brief 读取当前有效的区域中继配对绑定信息。
 * @param fsm     状态机实例指针。
 * @param binding 输出绑定信息指针。
 * @return 绑定有效且拷贝成功返回 true，否则返回 false 且不修改 *binding。
 */
bool sensor_fsm_get_binding(const sensor_fsm_t *fsm,
                            sensor_binding_t *binding);

/**
 * @brief 驱动传感器状态机单步推进并输出下一硬件动作。
 * @note 内部所有 32 位 4 MHz RAT 时间戳比较均使用 time_wrap.h 回绕安全宏。
 * @param fsm          状态机实例指针。
 * @param now_rat_tick 当前 4 MHz RAT 时间戳。
 * @param supply_uv    当前电容/供电电压（uV）。
 * @param action       输出动作描述符指针。
 * @return 参数合法且动作生成成功返回 true，否则返回 false。
 */
bool sensor_fsm_step(sensor_fsm_t *fsm,
                     uint32_t now_rat_tick,
                     uint32_t supply_uv,
                     sensor_fsm_action_t *action);

/**
 * @brief 在扫描态处理接收到的区域信标并筛选最强可入网候选。
 * @note 仅当处于 SCAN_BCN、join_permit=true 且 occupied_mask 未占满 9 槽位时接受。
 * @param fsm             状态机实例指针。
 * @param bcn             已解码的区域信标帧指针。
 * @param rssi_dbm        接收信号强度（dBm）。
 * @param rx_sfd_rat_tick 信标 SFD 捕获时刻 4 MHz RAT 时间戳。
 * @return 信标符合候选条件并被处理返回 true，否则返回 false。
 */
bool sensor_fsm_on_bcn_rx(sensor_fsm_t *fsm,
                          const proto_area_bcn_t *bcn,
                          int8_t rssi_dbm,
                          uint32_t rx_sfd_rat_tick);

/**
 * @brief 在入网态处理区域中继返回的 JOIN_RSP 并完成初始超帧相位对齐。
 * @note 拒绝或满额响应将清除候选并回退至 CHARGE_WAIT 等待补能后重扫。
 * @param fsm             状态机实例指针。
 * @param rsp             已解码的入网响应帧指针。
 * @param rx_sfd_rat_tick 响应 SFD 捕获时刻 4 MHz RAT 时间戳。
 * @return 接受并成功进入 STEADY_L1 返回 true，否则返回 false。
 */
bool sensor_fsm_on_join_rsp(sensor_fsm_t *fsm,
                            const proto_join_rsp_t *rsp,
                            uint32_t rx_sfd_rat_tick);

/**
 * @brief 缓存本轮采集到的温湿度测量值供 L1 首次发送与 L2 重传复用。
 * @param fsm           状态机实例指针。
 * @param temp_centi_c  温度（0.01 C/LSB）。
 * @param hum_centi_pct 湿度（0.01 %RH/LSB）。
 * @return 参数合法且缓存成功返回 true，否则返回 false。
 */
bool sensor_fsm_set_measurement(sensor_fsm_t *fsm,
                                int16_t temp_centi_c,
                                uint16_t hum_centi_pct);

/**
 * @brief 使用当前绑定、缓存测量值及 seq12 编码 13 字节 S_DATA 帧。
 * @note 处于 RETRY_L2 时自动置位 is_l2_retry=true，并保持相同 seq12 与采样值。
 * @param fsm     状态机实例指针。
 * @param buf     目标发送缓冲区。
 * @param max_len 目标缓冲区容量（至少 PROTO_S_DATA_LEN）。
 * @return 成功返回 PROTO_S_DATA_LEN（13），失败返回 0。
 */
size_t sensor_fsm_build_s_data(const sensor_fsm_t *fsm,
                               uint8_t *buf,
                               size_t max_len);

/**
 * @brief 在稳态或 L2 重传态处理 S_ACK，执行 PI 相位/频偏闭环跟踪并推进周期。
 * @note 会校验 slot_id 与 echo_seq_low 匹配；不匹配时拒绝且不修改任何状态。
 * @param fsm          状态机实例指针。
 * @param ack          已解码的 S_ACK 帧指针。
 * @param now_rat_tick 当前 4 MHz RAT 时间戳。
 * @return 帧被接受并处理返回 true，否则返回 false。
 */
bool sensor_fsm_on_s_ack(sensor_fsm_t *fsm,
                         const proto_s_ack_t *ack,
                         uint32_t now_rat_tick);

/**
 * @brief 处理发送后的同槽监听超时（JOIN_RSP 或 S_ACK 未到达）。
 * @note 稳态超时转入确定性 +1/+2 超帧 L2 重传，连续 3 轮失联后丢弃绑定重扫。
 * @param fsm          状态机实例指针。
 * @param now_rat_tick 当前 4 MHz RAT 时间戳。
 */
void sensor_fsm_on_tx_timeout(sensor_fsm_t *fsm, uint32_t now_rat_tick);

#endif                                                                         /* SENSOR_FSM_H */
