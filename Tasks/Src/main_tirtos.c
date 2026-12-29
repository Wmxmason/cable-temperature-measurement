/*
 * Copyright (c) 2016-2019, Texas Instruments Incorporated
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * *  Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * *  Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * *  Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/*
 *  ======== main_tirtos.c ========
 *  静态零堆 TI-RTOS 任务启动入口（Task_construct + 8 字节对齐静态栈）。
 */
#include <stddef.h>
#include <stdint.h>

#include <xdc/std.h>
#include <ti/sysbios/BIOS.h>
#include <ti/sysbios/knl/Task.h>

#include "Board.h"

/*
 * 应用模式选择（向后兼容仅定义 CTM_BENCH_MODE 的旧构建脚本）：
 * 0 = 传感器生产任务，1 = H3 最小区域中继桩，2 = 旧版台架任务，3 = H4 双板台架。
 */
#ifndef CTM_APP_MODE
#ifdef CTM_BENCH_MODE
#define CTM_APP_MODE            2
#else
#define CTM_APP_MODE            0
#endif
#endif

#if (CTM_APP_MODE == 0)
#include "sensor_task.h"
#elif (CTM_APP_MODE == 1)
#include "h3_relay_stub_task.h"
#elif (CTM_APP_MODE == 3)
#include "h4_bench_task.h"
#elif (CTM_APP_MODE == 2)
#ifndef CTM_BENCH_MODE
#define CTM_BENCH_MODE          0
#endif
#if (CTM_BENCH_MODE == 0)
extern void *temperature_task(void *arg);
#define CTM_LEGACY_TASK         temperature_task
#elif (CTM_BENCH_MODE == 1)
extern void *rf_bench_board_a_task(void *arg);
#define CTM_LEGACY_TASK         rf_bench_board_a_task
#elif (CTM_BENCH_MODE == 2)
extern void *rf_bench_board_b_task(void *arg);
#define CTM_LEGACY_TASK         rf_bench_board_b_task
#elif (CTM_BENCH_MODE == 3)
extern void *rf_bench_standby_task(void *arg);
#define CTM_LEGACY_TASK         rf_bench_standby_task
#else
#error "Unsupported CTM_BENCH_MODE (expected 0, 1, 2, or 3)"
#endif
#else
#error "Unsupported CTM_APP_MODE (expected 0, 1, 2, or 3)"
#endif

#define CTM_MAIN_TASK_STACK_SIZE 2048U                                         /* 静态主任务栈（字节） */

static Task_Struct s_main_task_struct;
static uint64_t s_main_task_stack[CTM_MAIN_TASK_STACK_SIZE / sizeof(uint64_t)];

static Void main_task_trampoline(UArg arg0, UArg arg1)
{
    (void)arg0;
    (void)arg1;

#if (CTM_APP_MODE == 0)
    sensor_task_run();
#elif (CTM_APP_MODE == 1)
    h3_relay_stub_task_run();
#elif (CTM_APP_MODE == 3)
    h4_bench_task_run();
#else
    (void)CTM_LEGACY_TASK(NULL);
#endif
}

/*
 *  ======== main ========
 */
int main(void)
{
    Task_Params task_params;

    Board_init();

    Task_Params_init(&task_params);
    task_params.stack = s_main_task_stack;
    task_params.stackSize = sizeof(s_main_task_stack);
    task_params.priority = 1;

    Task_construct(&s_main_task_struct,
                   main_task_trampoline,
                   &task_params,
                   NULL);

    BIOS_start();

    return 0;
}
