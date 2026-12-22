#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "Board.h"
#include "ntc.h"
#include <ti/drivers/ADC.h>
#include <ti/drivers/PIN.h>

#define TEST_SUPPLY_FIRST_RAW  3000U
#define TEST_NODE_FIRST_RAW    1400U

static struct ADC_Config adc_handles[] = {{Board_ADC_NTC}, {Board_ADC_VDDS}};
static unsigned int adc_open_count;
static unsigned int adc_close_count;
static unsigned int adc_init_count;
static unsigned int pin_open_count;
static uint_least8_t failed_open_index = UINT_LEAST8_MAX;
static int pin_open_fails;
static int pin_set_value_fails;
static int pin_enable_fails;
static int pin_disable_fails;
static bool pin_output_enabled;
static uint32_t pin_output_value;
static unsigned int pin_enable_count;
static unsigned int pin_disable_count;
static int_fast16_t supply_convert_status;
static int_fast16_t ntc_convert_status;
static uint32_t supply_uv;
static uint32_t ntc_uv;
static uint32_t supply_uv_sequence[32];
static uint32_t ntc_uv_sequence[32];
static unsigned int sequence_length;
static unsigned int supply_convert_count;
static unsigned int ntc_convert_count;
static PIN_Config requested_pin_config;

static void require(int condition, const char *message)
{
    if (!condition)
    {
        (void)fprintf(stderr, "%s\n", message);
        exit(EXIT_FAILURE);
    }
}

static void reset_mock(void)
{
    adc_open_count = 0U;
    adc_close_count = 0U;
    adc_init_count = 0U;
    pin_open_count = 0U;
    failed_open_index = UINT_LEAST8_MAX;
    pin_open_fails = 0;
    pin_set_value_fails = 0;
    pin_enable_fails = 0;
    pin_disable_fails = 0;
    pin_output_enabled = false;
    pin_output_value = 1U;
    pin_enable_count = 0U;
    pin_disable_count = 0U;
    supply_convert_status = ADC_STATUS_SUCCESS;
    ntc_convert_status = ADC_STATUS_SUCCESS;
    supply_uv = 3300000U;
    ntc_uv = 1650000U;
    sequence_length = 0U;
    supply_convert_count = 0U;
    ntc_convert_count = 0U;
    requested_pin_config = 0U;
}

void ADC_init(void)
{
    adc_init_count++;
}

void ADC_Params_init(ADC_Params *params)
{
    params->custom = NULL;
    params->isProtected = true;
}

ADC_Handle ADC_open(uint_least8_t index, ADC_Params *params)
{
    (void)params;
    adc_open_count++;
    if (index == failed_open_index)
    {
        return NULL;
    }
    return &adc_handles[index];
}

void ADC_close(ADC_Handle handle)
{
    (void)handle;
    adc_close_count++;
}

int_fast16_t ADC_convert(ADC_Handle handle, uint16_t *value)
{
    if (handle->id == Board_ADC_VDDS)
    {
        if (supply_convert_status != ADC_STATUS_SUCCESS)
        {
            return supply_convert_status;
        }
        supply_convert_count++;
        *value = sequence_length == 0U ? 1U :
                 (uint16_t)(TEST_SUPPLY_FIRST_RAW + supply_convert_count - 1U);
        return ADC_STATUS_SUCCESS;
    }

    require(pin_output_enabled && pin_output_value == 0U,
            "DIO6 must be driven low during NTC conversion");
    if (ntc_convert_status != ADC_STATUS_SUCCESS)
    {
        return ntc_convert_status;
    }
    ntc_convert_count++;
    *value = sequence_length == 0U ? 2U :
             (uint16_t)(TEST_NODE_FIRST_RAW + ntc_convert_count - 1U);
    return ADC_STATUS_SUCCESS;
}

uint32_t ADC_convertRawToMicroVolts(ADC_Handle handle, uint16_t value)
{
    if (sequence_length != 0U)
    {
        const bool is_supply = handle->id == Board_ADC_VDDS;
        const unsigned int first_raw = is_supply ? TEST_SUPPLY_FIRST_RAW : TEST_NODE_FIRST_RAW;
        const unsigned int index = value - first_raw;

        require(index < sequence_length, "unexpected raw code for channel calibration");
        return is_supply ? supply_uv_sequence[index] : ntc_uv_sequence[index];
    }

    return value == 1U ? supply_uv : ntc_uv;
}

PIN_Handle PIN_open(PIN_State *state, const PIN_Config pin_list[])
{
    pin_open_count++;
    requested_pin_config = pin_list[0];
    return pin_open_fails ? NULL : state;
}

PIN_Status PIN_setOutputEnable(PIN_Handle handle, PIN_Id pinId,
                               bool outputEnable)
{
    require(handle != NULL && pinId == Board_DIO6_AUX_SDA,
            "unexpected PIN_setOutputEnable target");
    if (outputEnable)
    {
        if (pin_enable_fails)
        {
            return PIN_NO_ACCESS;
        }
        pin_output_enabled = true;
        pin_enable_count++;
        return PIN_SUCCESS;
    }

    /* 即使注入关闭失败仍记录已尝试关断，避免掩盖后续状态断言。 */
    pin_output_enabled = false;
    pin_disable_count++;
    return pin_disable_fails ? PIN_NO_ACCESS : PIN_SUCCESS;
}

PIN_Status PIN_setOutputValue(PIN_Handle handle, PIN_Id pinId, uint32_t val)
{
    require(handle != NULL && pinId == Board_DIO6_AUX_SDA,
            "unexpected PIN_setOutputValue target");
    if (pin_set_value_fails)
    {
        return PIN_NO_ACCESS;
    }
    pin_output_value = val;
    return PIN_SUCCESS;
}

static void require_read(uint32_t new_supply_uv, uint32_t new_ntc_uv,
                         int32_t expected_centi_c, const char *message)
{
    int32_t actual = INT32_MIN;

    supply_uv = new_supply_uv;
    ntc_uv = new_ntc_uv;
    require(ntc_read(&actual) == NTC_OK, message);
    require(abs(actual - expected_centi_c) <= 1, message);
    require(!pin_output_enabled && pin_enable_count == pin_disable_count,
            "DIO6 was not restored to high-Z after read");
}

static void require_error(uint32_t new_supply_uv, uint32_t new_ntc_uv,
                          ntc_status_t expected, const char *message)
{
    const int32_t sentinel = 123456789;
    int32_t actual = sentinel;

    supply_uv = new_supply_uv;
    ntc_uv = new_ntc_uv;
    require(ntc_read(&actual) == expected, message);
    require(actual == sentinel, "read error changed output");
    require(!pin_output_enabled && pin_enable_count == pin_disable_count,
            "DIO6 was not restored to high-Z after read error");
}

static void test_normal(void)
{
    const int32_t sentinel = 123456789;
    int32_t actual = sentinel;

    reset_mock();
    require(ntc_read(&actual) == NTC_ERROR_INIT && actual == sentinel,
            "read before init is incorrect");
    require(ntc_init(), "normal initialization failed");
    require(adc_init_count == 1U && adc_open_count == 2U && pin_open_count == 1U,
            "initialization resource sequence is incorrect");
    require((requested_pin_config & 0xffU) == Board_DIO6_AUX_SDA &&
            (requested_pin_config & PIN_GPIO_OUTPUT_EN) == 0U &&
            (requested_pin_config & PIN_GPIO_LOW) != 0U &&
            !pin_output_enabled,
            "DIO6 is not initialized as high-Z with low latch");
    require(ntc_init() && adc_open_count == 2U && pin_open_count == 1U,
            "repeated initialization reopened resources");

    require_read(3300000U, 1650000U, 2500, "1.65V at 3.3V is not 25C");
    require_read(3000000U, 1500000U, 2500,
                 "same divider ratio at a different supply is not 25C");
    require_read(3300000U, 790041U, 0, "0C table value is incorrect");
    require_read(3300000U, 2427898U, 5000, "50C table value is incorrect");

    supply_convert_status = -1;
    require_error(3300000U, 1650000U, NTC_ERROR_ADC,
                  "supply ADC failure did not propagate");
    supply_convert_status = ADC_STATUS_SUCCESS;
    ntc_convert_status = -1;
    require_error(3300000U, 1650000U, NTC_ERROR_ADC,
                  "NTC ADC failure did not propagate");
    ntc_convert_status = ADC_STATUS_SUCCESS;

    require_error(3300000U, 0U, NTC_ERROR_INPUT, "zero rail input is incorrect");
    require_error(3300000U, 10000U, NTC_ERROR_INPUT, "low rail margin is incorrect");
    require_error(3300000U, 3300000U, NTC_ERROR_INPUT, "supply rail input is incorrect");
    require_error(3300000U, 3290000U, NTC_ERROR_INPUT, "high rail margin is incorrect");
    require_error(20000U, 10000U, NTC_ERROR_INPUT, "low supply input is incorrect");
    require_error(3300000U, 30000U, NTC_ERROR_RANGE, "high resistance range is incorrect");
    require_error(3300000U, 3267000U, NTC_ERROR_RANGE, "low resistance range is incorrect");
    require(ntc_read(NULL) == NTC_ERROR_INPUT, "null output error is incorrect");
    require_read(3300000U, 1650000U, 2500,
                 "valid probe input did not recover after read errors");
}

static void test_average(void)
{
    const unsigned int sample_count = 32U;
    ntc_sample_stats_t stats;
    int32_t actual = INT32_MIN;
    unsigned int i;

    reset_mock();
    require(ntc_init(), "averaging initialization failed");
    sequence_length = sample_count;
    for (i = 0U; i < sequence_length / 2U; i++)
    {
        supply_uv_sequence[i] = 3200000U;
        ntc_uv_sequence[i] = 1500000U;
    }
    for (; i < sequence_length; i++)
    {
        supply_uv_sequence[i] = 3400000U;
        ntc_uv_sequence[i] = 1800000U;
    }

    require(ntc_read_with_stats(&actual, &stats) == NTC_OK && actual == 2500,
            "paired ADC averaging did not preserve the expected divider result");
    require(supply_convert_count == sequence_length &&
            ntc_convert_count == sequence_length,
            "paired ADC averaging did not perform 32 conversions per channel");
    require(stats.supply_uv == 3300000U && stats.node_uv == 1650000U,
            "diagnostics did not report both channel averages");
    require(stats.supply_raw_min == TEST_SUPPLY_FIRST_RAW &&
            stats.supply_raw_max == TEST_SUPPLY_FIRST_RAW + sample_count - 1U &&
            stats.node_raw_min == TEST_NODE_FIRST_RAW &&
            stats.node_raw_max == TEST_NODE_FIRST_RAW + sample_count - 1U,
            "diagnostics did not report both raw sample ranges");

    sequence_length = 0U;
    ntc_convert_status = -1;
    require(ntc_read_with_stats(&actual, &stats) == NTC_ERROR_ADC && actual == 2500 &&
            stats.supply_uv == 3300000U && stats.node_uv == 1650000U &&
            stats.supply_raw_min == TEST_SUPPLY_FIRST_RAW &&
            stats.supply_raw_max == TEST_SUPPLY_FIRST_RAW + sample_count - 1U &&
            stats.node_raw_min == TEST_NODE_FIRST_RAW &&
            stats.node_raw_max == TEST_NODE_FIRST_RAW + sample_count - 1U,
            "failed ADC batch changed the last successful outputs");
}

static void test_ntc_open_failure(void)
{
    int32_t actual = 1;

    reset_mock();
    failed_open_index = Board_ADC_NTC;
    require(!ntc_init(), "NTC ADC open failure was accepted");
    require(adc_open_count == 1U && adc_close_count == 0U && pin_open_count == 0U,
            "NTC ADC open failure cleanup is incorrect");
    require(ntc_read(&actual) == NTC_ERROR_INIT, "failed initialization published state");
}

static void test_supply_open_failure(void)
{
    int32_t actual = 1;

    reset_mock();
    failed_open_index = Board_ADC_VDDS;
    require(!ntc_init(), "supply ADC open failure was accepted");
    require(adc_open_count == 2U && adc_close_count == 1U && pin_open_count == 0U,
            "supply ADC open failure cleanup is incorrect");
    require(ntc_read(&actual) == NTC_ERROR_INIT, "failed initialization published state");
}

static void test_pin_open_failure(void)
{
    int32_t actual = 1;

    reset_mock();
    pin_open_fails = 1;
    require(!ntc_init(), "PIN open failure was accepted");
    require(adc_open_count == 2U && adc_close_count == 2U && pin_open_count == 1U,
            "PIN open failure cleanup is incorrect");
    require(ntc_read(&actual) == NTC_ERROR_INIT, "failed initialization published state");
}

static void test_pin_gate_failure(void)
{
    const int32_t sentinel = 123456789;
    int32_t actual = sentinel;

    reset_mock();
    require(ntc_init(), "pin gate failure test initialization failed");

    pin_set_value_fails = 1;
    require(ntc_read(&actual) == NTC_ERROR_ADC && actual == sentinel,
            "PIN_setOutputValue failure did not return NTC_ERROR_ADC");
    require(!pin_output_enabled,
            "DIO6 must remain disabled after PIN_setOutputValue failure");
    pin_set_value_fails = 0;

    pin_enable_fails = 1;
    require(ntc_read(&actual) == NTC_ERROR_ADC && actual == sentinel,
            "PIN_setOutputEnable(true) failure did not return NTC_ERROR_ADC");
    require(!pin_output_enabled,
            "DIO6 must remain disabled after PIN_setOutputEnable(true) failure");
    pin_enable_fails = 0;

    pin_disable_fails = 1;
    require(ntc_read(&actual) == NTC_ERROR_ADC && actual == sentinel,
            "PIN_setOutputEnable(false) failure did not return NTC_ERROR_ADC");
    require(!pin_output_enabled,
            "DIO6 must be disabled after PIN_setOutputEnable(false) failure");
    pin_disable_fails = 0;

    supply_uv = 3300000U;
    ntc_uv = 1650000U;
    require(ntc_read(&actual) == NTC_OK && abs(actual - 2500) <= 1 &&
            !pin_output_enabled,
            "read did not recover after PIN gate failures");
}

static void test_supply_only(void)
{
    const unsigned int sample_count = 32U;
    const uint32_t sentinel = 0x5A5A5A5AU;
    uint32_t uv = sentinel;
    unsigned int i;

    reset_mock();
    require(ntc_read_supply_uv(&uv) == NTC_ERROR_INIT && uv == sentinel,
            "supply read before init is incorrect");
    require(ntc_init(), "supply-only initialization failed");
    require(ntc_read_supply_uv(NULL) == NTC_ERROR_INPUT,
            "null supply output error is incorrect");

    sequence_length = sample_count;
    for (i = 0U; i < sequence_length / 2U; i++)
    {
        supply_uv_sequence[i] = 3200000U;
    }
    for (; i < sequence_length; i++)
    {
        supply_uv_sequence[i] = 3400000U;
    }

    uv = sentinel;
    require(ntc_read_supply_uv(&uv) == NTC_OK && uv == 3300000U,
            "supply-only averaging result is incorrect");
    require(supply_convert_count == sample_count && ntc_convert_count == 0U,
            "supply-only read did not sample only VDDS 32 times");
    require(pin_enable_count == 0U && pin_disable_count == 0U &&
            !pin_output_enabled,
            "supply-only read must not touch DIO6");

    sequence_length = 0U;
    uv = sentinel;
    supply_convert_status = -1;
    require(ntc_read_supply_uv(&uv) == NTC_ERROR_ADC && uv == sentinel,
            "supply ADC failure did not propagate or mutated output");
    require(pin_enable_count == 0U && pin_disable_count == 0U &&
            !pin_output_enabled,
            "supply-only ADC failure must not touch DIO6");
    supply_convert_status = ADC_STATUS_SUCCESS;

    uv = sentinel;
    supply_uv = 20000U;
    require(ntc_read_supply_uv(&uv) == NTC_ERROR_INPUT && uv == sentinel,
            "low supply boundary did not return NTC_ERROR_INPUT");
    require(pin_enable_count == 0U && pin_disable_count == 0U &&
            !pin_output_enabled,
            "supply-only low supply check must not touch DIO6");
}

int main(int argc, char *argv[])
{
    if (argc != 2)
    {
        (void)fprintf(stderr,
                      "usage: %s normal|average|ntc-open|supply-open|pin-open|pin-gate-fail|supply-only\n",
                      argv[0]);
        return EXIT_FAILURE;
    }
    if (strcmp(argv[1], "normal") == 0)
    {
        test_normal();
    }
    else if (strcmp(argv[1], "average") == 0)
    {
        test_average();
    }
    else if (strcmp(argv[1], "ntc-open") == 0)
    {
        test_ntc_open_failure();
    }
    else if (strcmp(argv[1], "supply-open") == 0)
    {
        test_supply_open_failure();
    }
    else if (strcmp(argv[1], "pin-open") == 0)
    {
        test_pin_open_failure();
    }
    else if (strcmp(argv[1], "pin-gate-fail") == 0)
    {
        test_pin_gate_failure();
    }
    else if (strcmp(argv[1], "supply-only") == 0)
    {
        test_supply_only();
    }
    else
    {
        return EXIT_FAILURE;
    }
    (void)puts("ntc_driver_test: PASS");
    return EXIT_SUCCESS;
}
