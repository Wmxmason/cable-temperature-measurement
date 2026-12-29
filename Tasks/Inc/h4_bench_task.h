#ifndef H4_BENCH_TASK_H
#define H4_BENCH_TASK_H

#include <stdint.h>

/*
 * H4 双板实板台架验证任务接口与可覆写编译期配置。
 * 本头文件保持可移植性，不依赖 TI-RTOS 或 XDC 头文件。
 */

#ifndef CTM_H4_ROLE
#define CTM_H4_ROLE                     0U                                     /* 0=板A主发中继，1=板B应答中继 */
#endif

#ifndef CTM_ENABLE_UART_LOG
#define CTM_ENABLE_UART_LOG             1U                                     /* H4 台架默认开启 115200 UART 日志 */
#endif

/**
 * @brief H4 双板实板验证任务主循环入口（永不返回）。
 * @note 调用前须已完成 Board_init()；启动阶段执行 RTCSUBSECINC 硬件微调与
 *       Standby 保持自检，随后进入 1,000.00 ms 超帧双 PHY 闭环测试
 *       （L0/P0/P2/P4 LBT-BUSY 与 W_byp SL-LRM）。全部缓冲静态分配，零堆占用。
 */
void h4_bench_task_run(void);

#endif                                                                         /* H4_BENCH_TASK_H */
