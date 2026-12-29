#ifndef TEST_TI_DRIVERS_DPL_HWIP_H
#define TEST_TI_DRIVERS_DPL_HWIP_H

#include <stdint.h>

extern uintptr_t HwiP_disable(void);
extern void HwiP_restore(uintptr_t key);

#endif                                                                         /* TEST_TI_DRIVERS_DPL_HWIP_H */
