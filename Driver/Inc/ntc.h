#ifndef NTC_H
#define NTC_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    NTC_OK = 0,
    NTC_ERROR_INIT,
    NTC_ERROR_ADC,
    NTC_ERROR_INPUT,
    NTC_ERROR_RANGE
} ntc_status_t;

typedef struct
{
    uint32_t supply_uv;
    uint32_t node_uv;
    uint16_t supply_raw_min;
    uint16_t supply_raw_max;
    uint16_t node_raw_min;
    uint16_t node_raw_max;
} ntc_sample_stats_t;

/* 调用前完成 Board_init()，由单个任务持有 NTC 采样资源。 */
bool ntc_init(void);
ntc_status_t ntc_read(int32_t *temperature_centi_c);
/* 可选返回同批采样的平均电压和原始码范围，失败时不更新输出。 */
ntc_status_t ntc_read_with_stats(int32_t *temperature_centi_c, ntc_sample_stats_t *stats);
/* 仅采样 VDDS（32 次均值），不拉低 DIO6 以保持零分压漏电，供射频唤醒前
 * 供电门控使用；失败时不更新输出。
 */
ntc_status_t ntc_read_supply_uv(uint32_t *supply_uv);

#endif                                                                         /* NTC_H */
