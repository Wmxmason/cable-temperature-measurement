#ifndef TIME_WRAP_H
#define TIME_WRAP_H

#include <stdbool.h>
#include <stdint.h>

/*
 * 32 位无符号时间戳回绕安全比较宏（如 CC1310 4 MHz RAT，约 1073.74 s 回绕）。
 * 依赖二补码无符号模 2^32 减法；两次采样间隔须严格小于 0x80000000U
 * （4 MHz 下约 536.87 s），否则差值符号将发生反转。
 */

/* 计算有符号时间差 (a - b)，a 领先 b 为正，落后为负。 */
#define TIME_DIFF(a, b) ((int32_t)((uint32_t)(a) - (uint32_t)(b)))

/* 判断时间戳 a 是否大于或等于时间戳 b（跨零回绕安全）。 */
#define TIME_AFTER_EQ(a, b) (TIME_DIFF((a), (b)) >= 0)

/* 判断时间戳 a 是否严格早于时间戳 b（跨零回绕安全）。 */
#define TIME_BEFORE(a, b) (TIME_DIFF((a), (b)) < 0)

/* 计算从 start 到 now 经过的无符号 tick 数（支持完整 32 位回绕区间）。 */
#define TIME_ELAPSED(now, start) ((uint32_t)((uint32_t)(now) - (uint32_t)(start)))

#endif                                                                         /* TIME_WRAP_H */
