#ifndef TEST_TI_DEVICES_CC13X0_INC_HW_TYPES_H
#define TEST_TI_DEVICES_CC13X0_INC_HW_TYPES_H

#include <stdint.h>

extern volatile uint32_t *test_hwreg_resolve(uint32_t addr);

#define HWREG(x) (*test_hwreg_resolve((uint32_t)(x)))

#endif                                                                         /* TEST_TI_DEVICES_CC13X0_INC_HW_TYPES_H */
