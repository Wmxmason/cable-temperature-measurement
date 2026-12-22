#include <stddef.h>

#include <ti/drivers/ADC.h>
#include <ti/drivers/PIN.h>

#include "Board.h"
#include "ntc.h"
#include "ntc_curve.h"

#define NTC_DIVIDER_OHM      10000.0f
#define NTC_RAIL_MARGIN_UV   10000U
#define NTC_SAMPLE_COUNT     32U

typedef struct
{
    uint64_t sum_uv;
    uint16_t raw_min;
    uint16_t raw_max;
} ntc_adc_samples_t;

static ADC_Handle ntc_adc;
static ADC_Handle ntc_supply_adc;
static PIN_State ntc_pin_state;
static PIN_Handle ntc_pin;

/* 3V3-433 → NTC → DIO5 → R5(10kΩ) → DIO6，空闲高阻以消除待机分压漏电。 */
static const PIN_Config ntc_pin_table[] = {
    Board_DIO6_AUX_SDA | PIN_INPUT_DIS | PIN_NOPULL | PIN_IRQ_DIS |
    PIN_GPIO_OUTPUT_DIS | PIN_GPIO_LOW | PIN_PUSHPULL | PIN_DRVSTR_MIN,
    PIN_TERMINATE
};

static bool ntc_sample_voltage(ADC_Handle adc, ntc_adc_samples_t *samples)
{
    uint16_t raw;

    if (ADC_convert(adc, &raw) != ADC_STATUS_SUCCESS)
    {
        return false;
    }

    samples->sum_uv += ADC_convertRawToMicroVolts(adc, raw);
    if (raw < samples->raw_min)
    {
        samples->raw_min = raw;
    }
    if (raw > samples->raw_max)
    {
        samples->raw_max = raw;
    }
    return true;
}

bool ntc_init(void)
{
    ADC_Params params;
    ADC_Handle adc;
    ADC_Handle supply_adc;
    PIN_Handle pin;

    if (ntc_adc != NULL)
    {
        return true;
    }

    ADC_init();
    ADC_Params_init(&params);
    adc = ADC_open(Board_ADC_NTC, &params);
    if (adc == NULL)
    {
        return false;
    }

    supply_adc = ADC_open(Board_ADC_VDDS, &params);
    if (supply_adc == NULL)
    {
        ADC_close(adc);
        return false;
    }

    pin = PIN_open(&ntc_pin_state, ntc_pin_table);
    if (pin == NULL)
    {
        ADC_close(supply_adc);
        ADC_close(adc);
        return false;
    }

    ntc_pin = pin;
    ntc_adc = adc;
    ntc_supply_adc = supply_adc;
    return true;
}

ntc_status_t ntc_read(int32_t *temperature_centi_c)
{
    return ntc_read_with_stats(temperature_centi_c, NULL);
}

ntc_status_t ntc_read_with_stats(int32_t *temperature_centi_c, ntc_sample_stats_t *stats)
{
    ntc_adc_samples_t supply_samples = {.raw_min = UINT16_MAX};
    ntc_adc_samples_t node_samples = {.raw_min = UINT16_MAX};
    uint32_t supply_uv;
    uint32_t adc_uv;
    uint32_t sample;
    bool sample_ok;
    bool disable_ok;
    float resistance_ohm;

    if (ntc_adc == NULL || ntc_pin == NULL)
    {
        return NTC_ERROR_INIT;
    }

    if (temperature_centi_c == NULL)
    {
        return NTC_ERROR_INPUT;
    }

    /* 仅在采样窗口内将 DIO6 拉低形成分压，降低待机漏电流。 */
    if (PIN_setOutputValue(ntc_pin, Board_DIO6_AUX_SDA, 0U) != PIN_SUCCESS)
    {
        return NTC_ERROR_ADC;
    }

    if (PIN_setOutputEnable(ntc_pin, Board_DIO6_AUX_SDA, true) != PIN_SUCCESS)
    {
        (void)PIN_setOutputEnable(ntc_pin, Board_DIO6_AUX_SDA, false);
        return NTC_ERROR_ADC;
    }

    sample_ok = true;
    /* VDDS 与 3V3-433 经磁珠相连；先采 VDDS 可为 DIO5 提供自然建立时间。 */
    for (sample = 0U; sample < NTC_SAMPLE_COUNT; sample++)
    {
        if (!ntc_sample_voltage(ntc_supply_adc, &supply_samples) ||
            !ntc_sample_voltage(ntc_adc, &node_samples))
        {
            sample_ok = false;
            break;
        }
    }

    /* 无论采样成败均恢复 DIO6 高阻态，再统一检查错误。 */
    disable_ok = (PIN_setOutputEnable(ntc_pin, Board_DIO6_AUX_SDA, false) ==
                  PIN_SUCCESS);
    if (!sample_ok || !disable_ok)
    {
        return NTC_ERROR_ADC;
    }

    supply_uv = (uint32_t)(supply_samples.sum_uv / NTC_SAMPLE_COUNT);
    adc_uv = (uint32_t)(node_samples.sum_uv / NTC_SAMPLE_COUNT);

    if (supply_uv <= 2U * NTC_RAIL_MARGIN_UV ||
        adc_uv <= NTC_RAIL_MARGIN_UV || adc_uv >= supply_uv ||
        supply_uv - adc_uv <= NTC_RAIL_MARGIN_UV)
    {
        return NTC_ERROR_INPUT;
    }

    resistance_ohm = NTC_DIVIDER_OHM * (float)(supply_uv - adc_uv) / (float)adc_uv;
    if (!ntc_curve_temperature(resistance_ohm, temperature_centi_c))
    {
        return NTC_ERROR_RANGE;
    }

    if (stats != NULL)
    {
        stats->supply_uv = supply_uv;
        stats->node_uv = adc_uv;
        stats->supply_raw_min = supply_samples.raw_min;
        stats->supply_raw_max = supply_samples.raw_max;
        stats->node_raw_min = node_samples.raw_min;
        stats->node_raw_max = node_samples.raw_max;
    }

    return NTC_OK;
}

ntc_status_t ntc_read_supply_uv(uint32_t *supply_uv)
{
    ntc_adc_samples_t supply_samples = {.raw_min = UINT16_MAX};
    uint32_t avg_uv;
    uint32_t sample;

    if (ntc_adc == NULL || ntc_supply_adc == NULL)
    {
        return NTC_ERROR_INIT;
    }

    if (supply_uv == NULL)
    {
        return NTC_ERROR_INPUT;
    }

    /* 仅采 VDDS，不使能 DIO6 输出，确保射频唤醒前门控检测零分压漏电。 */
    for (sample = 0U; sample < NTC_SAMPLE_COUNT; sample++)
    {
        if (!ntc_sample_voltage(ntc_supply_adc, &supply_samples))
        {
            return NTC_ERROR_ADC;
        }
    }

    avg_uv = (uint32_t)(supply_samples.sum_uv / NTC_SAMPLE_COUNT);
    if (avg_uv <= 2U * NTC_RAIL_MARGIN_UV)
    {
        return NTC_ERROR_INPUT;
    }

    *supply_uv = avg_uv;
    return NTC_OK;
}
