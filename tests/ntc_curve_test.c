#include <limits.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "ntc_curve.h"

#define ARRAY_COUNT(array) (sizeof(array) / sizeof((array)[0]))

static const float resistance_ohm[] = {
    277225.1f, 211512.9f, 157245.9f, 116610.3f, 87428.8f, 66924.8f,
    51815.4f, 40450.5f, 31770.0f, 24935.0f, 19681.9f, 15621.2f,
    12465.4f, 10000.0f, 8064.4f, 6537.5f, 5327.1f, 4383.2f,
    3592.0f, 2972.2f, 2471.8f, 2065.9f, 1735.3f, 1464.8f,
    1242.5f, 1059.0f, 908.3f, 781.6f, 674.4f, 585.8f,
    508.3f, 441.2f, 383.5f, 334.1f, 292.4f, 256.5f, 225.8f
};

static void require(int condition, const char *message)
{
    if (!condition)
    {
        (void)fprintf(stderr, "%s\n", message);
        exit(EXIT_FAILURE);
    }
}

static void test_tabulated_points_and_monotonicity(void)
{
    size_t i;
    int32_t previous = INT32_MIN;

    for (i = 0U; i < ARRAY_COUNT(resistance_ohm); i++)
    {
        const int32_t expected = (-40 + (int32_t)i * 5) * 100;
        int32_t actual = INT32_MIN;

        require(ntc_curve_temperature(resistance_ohm[i], &actual),
                "tabulated resistance was rejected");
        require(actual == expected, "tabulated resistance temperature is incorrect");
        require(actual > previous,
                "temperature is not strictly monotonic as resistance decreases");
        previous = actual;
    }
}

static void test_interpolation(void)
{
    size_t i;

    /* 用分段 Beta 模型正向生成阻值，检查每个区间内的 0.01℃ 温点。 */
    for (i = 1U; i < ARRAY_COUNT(resistance_ohm); i++)
    {
        const int32_t start_centi_c = (-40 + (int32_t)(i - 1U) * 5) * 100;
        const double start_k = start_centi_c / 100.0 + 273.15;
        const double end_k = start_k + 5.0;
        const double start_ohm = resistance_ohm[i - 1U];
        const double end_ohm = resistance_ohm[i];
        const double beta = log(start_ohm / end_ohm) / (1.0 / start_k - 1.0 / end_k);
        int32_t offset;

        for (offset = 1; offset < 500; offset++)
        {
            const double temperature_k = start_k + offset / 100.0;
            const double resistance = start_ohm * exp(beta * (1.0 / temperature_k - 1.0 / start_k));
            int32_t actual = INT32_MIN;

            require(ntc_curve_temperature((float)resistance, &actual),
                    "in-range model resistance was rejected");
            require(actual == start_centi_c + offset,
                    "interpolation did not recover the model temperature");
        }
    }
}

static void test_boundaries_and_invalid_inputs(void)
{
    const int32_t sentinel = 123456789;
    int32_t actual;

    actual = sentinel;
    require(ntc_curve_temperature(277225.1f, &actual) && actual == -4000,
            "lower-temperature table boundary is incorrect");
    actual = sentinel;
    require(ntc_curve_temperature(225.8f, &actual) && actual == 14000,
            "upper-temperature table boundary is incorrect");

    actual = sentinel;
    require(!ntc_curve_temperature(300000.0f, &actual) && actual == sentinel,
            "resistance above table must fail without clamping or output mutation");
    actual = sentinel;
    require(!ntc_curve_temperature(200.0f, &actual) && actual == sentinel,
            "resistance below table must fail without clamping or output mutation");
    actual = sentinel;
    require(!ntc_curve_temperature(NAN, &actual) && actual == sentinel,
            "NaN resistance must fail without output mutation");
    actual = sentinel;
    require(!ntc_curve_temperature(INFINITY, &actual) && actual == sentinel,
            "positive infinity resistance must fail without output mutation");
    actual = sentinel;
    require(!ntc_curve_temperature(-INFINITY, &actual) && actual == sentinel,
            "negative infinity resistance must fail without output mutation");
    require(!ntc_curve_temperature(10000.0f, NULL),
            "null output pointer must fail");
}

static void test_adjacent_resistances_are_monotonic(void)
{
    int32_t warmer;
    int32_t colder;

    require(ntc_curve_temperature(276994.96875f, &warmer) &&
            ntc_curve_temperature(276995.0f, &colder) && colder <= warmer,
            "increasing resistance caused a centidegree increase");
}

int main(void)
{
    test_tabulated_points_and_monotonicity();
    test_interpolation();
    test_boundaries_and_invalid_inputs();
    test_adjacent_resistances_are_monotonic();
    (void)puts("ntc_curve_test: PASS");
    return EXIT_SUCCESS;
}
