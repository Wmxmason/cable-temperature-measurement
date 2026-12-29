#ifndef TEST_TI_DEVICES_CC13X0_DRIVERLIB_AON_WUC_H
#define TEST_TI_DEVICES_CC13X0_DRIVERLIB_AON_WUC_H

#include <stdint.h>

#define AONWUC_AUX_ALLOW_SLEEP  0x00000000UL
#define AONWUC_AUX_WAKEUP       0x00000001UL
#define AONWUC_AUX_POWER_ON     0x00000020UL

extern void AONWUCAuxWakeupEvent(uint32_t ui32Mode);
extern uint32_t AONWUCPowerStatusGet(void);

#endif                                                                         /* TEST_TI_DEVICES_CC13X0_DRIVERLIB_AON_WUC_H */
