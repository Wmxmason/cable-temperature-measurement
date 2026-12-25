#ifndef SENSOR_TASK_H
#define SENSOR_TASK_H

#include <stdint.h>

/*
 * V3.0 CC1310 传感器生产任务接口与可覆写编译期配置。
 * 本头文件保持可移植性，不依赖 TI-RTOS 或 XDC 头文件。
 */

#ifndef CTM_SENSOR_ID
#define CTM_SENSOR_ID                   0x0101U                                /* 传感器节点编号 */
#endif

#ifndef CTM_ENABLE_UART_LOG
#define CTM_ENABLE_UART_LOG             0U                                     /* 生产默认关闭 UART 日志降耗 */
#endif

#ifndef CTM_POWER_SENSE_USE_VIN_DIVIDER
#define CTM_POWER_SENSE_USE_VIN_DIVIDER 0U                                     /* 0=选项A(VDDS)，1=选项B(VIN分压) */
#endif

#if (CTM_POWER_SENSE_USE_VIN_DIVIDER == 0U)
#ifndef CTM_SENSOR_COLD_MIN_UV
#define CTM_SENSOR_COLD_MIN_UV          3000000U                               /* 选项A冷启动准入电压（3.00 V） */
#endif
#ifndef CTM_SENSOR_STEADY_MIN_UV
#define CTM_SENSOR_STEADY_MIN_UV        2850000U                               /* 选项A稳态欠压门限（2.85 V） */
#endif
#ifndef CTM_SENSOR_NVS_WRITE_MIN_UV
#define CTM_SENSOR_NVS_WRITE_MIN_UV     2900000U                               /* 选项A写 Flash 最小电压（2.90 V） */
#endif
#else
#ifndef CTM_SENSOR_COLD_MIN_UV
#define CTM_SENSOR_COLD_MIN_UV          4500000U                               /* 选项B冷启动准入电压（4.50 V） */
#endif
#ifndef CTM_SENSOR_STEADY_MIN_UV
#define CTM_SENSOR_STEADY_MIN_UV        3200000U                               /* 选项B稳态欠压门限（3.20 V） */
#endif
#ifndef CTM_SENSOR_NVS_WRITE_MIN_UV
#define CTM_SENSOR_NVS_WRITE_MIN_UV     3800000U                               /* 选项B写 Flash 最小电压（3.80 V） */
#endif
#ifndef CTM_VIN_DIVIDER_NUM
#define CTM_VIN_DIVIDER_NUM             2U                                     /* VIN 分压换算分子（默认 1:1） */
#endif
#ifndef CTM_VIN_DIVIDER_DEN
#define CTM_VIN_DIVIDER_DEN             1U                                     /* VIN 分压换算分母 */
#endif
#endif

#ifndef CTM_SENSOR_SNIFF_RSSI_THR_DBM
#define CTM_SENSOR_SNIFF_RSSI_THR_DBM   ((int8_t)(-98))                        /* 嗅探载波侦听门限（dBm） */
#endif

#ifndef CTM_SENSOR_SNIFF_WINDOW_MS
#define CTM_SENSOR_SNIFF_WINDOW_MS      250U                                   /* 分段嗅探基准窗宽（ms） */
#endif

#ifndef CTM_SENSOR_WDT_TIMEOUT_MS
#define CTM_SENSOR_WDT_TIMEOUT_MS       10000U                                 /* 活动态看门狗超时（10 s） */
#endif

#ifndef CTM_SENSOR_HUMIDITY_INVALID
#define CTM_SENSOR_HUMIDITY_INVALID     0xFFFFU                                /* 未贴装湿度探头无效哨兵值 */
#endif

#ifndef CTM_SENSOR_TEMP_FAULT_SENTINEL
#define CTM_SENSOR_TEMP_FAULT_SENTINEL  ((int16_t)(-32768))                    /* NTC 采样失败哨兵值 */
#endif

/**
 * @brief V3.0 传感器节点主循环入口（永不返回）。
 * @note 调用前须已完成 Board_init()；内部全部缓冲区与状态对象均静态分配，
 *       零动态堆占用，适用于静态 Task_construct() 启动。
 */
void sensor_task_run(void);

#endif                                                                         /* SENSOR_TASK_H */
