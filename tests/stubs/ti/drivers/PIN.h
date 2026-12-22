#ifndef TEST_TI_DRIVERS_PIN_H
#define TEST_TI_DRIVERS_PIN_H

#include <stdbool.h>
#include <stdint.h>

typedef uint8_t PIN_Id;
typedef uint32_t PIN_Config;

typedef struct PIN_State_s
{
    unsigned int unused;
} PIN_State;

typedef PIN_State *PIN_Handle;

typedef enum
{
    PIN_SUCCESS = 0,
    PIN_ALREADY_ALLOCATED = 1,
    PIN_NO_ACCESS = 2,
    PIN_UNSUPPORTED = 3
} PIN_Status;

#define PIN_INPUT_DIS       (1UL << 8)
#define PIN_NOPULL          (1UL << 9)
#define PIN_IRQ_DIS         (1UL << 10)
#define PIN_GPIO_OUTPUT_DIS 0UL
#define PIN_GPIO_OUTPUT_EN  (1UL << 11)
#define PIN_GPIO_LOW        (1UL << 12)
#define PIN_PUSHPULL        (1UL << 13)
#define PIN_DRVSTR_MIN      (1UL << 14)
#define PIN_TERMINATE       0U

PIN_Handle PIN_open(PIN_State *state, const PIN_Config pin_list[]);
PIN_Status PIN_setOutputEnable(PIN_Handle handle, PIN_Id pinId,
                               bool outputEnable);
PIN_Status PIN_setOutputValue(PIN_Handle handle, PIN_Id pinId, uint32_t val);

#endif                                                                         /* TEST_TI_DRIVERS_PIN_H */
