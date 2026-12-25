#ifndef H3_RELAY_STUB_TASK_H
#define H3_RELAY_STUB_TASK_H

#include <stdint.h>

/*
 * H3 最小区域中继桩任务接口与可覆写编译期配置。
 * 本头文件保持可移植性，不依赖 TI-RTOS 或 XDC 头文件。
 */

#ifndef CTM_H3_RELAY_AREA_ID
#define CTM_H3_RELAY_AREA_ID            1U                                     /* 区域中继编号（默认 ch1） */
#endif

#ifndef CTM_H3_RELAY_DROP_L1_EVERY_N
#define CTM_H3_RELAY_DROP_L1_EVERY_N    3U                                     /* 每 N 帧丢弃 1 次 L1 ACK（0=关闭） */
#endif

#ifndef CTM_ENABLE_UART_LOG
#define CTM_ENABLE_UART_LOG             1U                                     /* 台架中继桩默认开启 UART 日志 */
#endif

/**
 * @brief H3 最小区域中继桩主循环入口（永不返回）。
 * @note 调用前须已完成 Board_init()；实现 V3.0 1,000 ms 超帧
 *       （L0 长前导信标、L1 S_DATA/S_ACK 与可控丢 ACK、L2 JOIN/重传），
 *       全部状态与缓冲静态分配，零动态堆占用。
 */
void h3_relay_stub_task_run(void);

#endif                                                                         /* H3_RELAY_STUB_TASK_H */
