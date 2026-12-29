#ifndef TEST_CC13X0_DRIVERLIB_RF_MAILBOX_H
#define TEST_CC13X0_DRIVERLIB_RF_MAILBOX_H

#include <stdint.h>

/*
 * 与 TI SimpleLink CC13x0 SDK 4.20.02.07 driverlib/rf_mailbox.h
 * 位编码完全一致的覆盖宏定义（供宿主机单测直接编译 smartrf_settings_lrm.c）。
 */
#define ADI_VAL_MASK(addr, mask, value) \
    (((addr) & 1) ? (((mask) & 0x0F) | (((value) & 0x0F) << 4)) : \
     ((((mask) & 0x0F) << 4) | ((value) & 0x0F)))

#define HW_REG_OVERRIDE(addr, val) \
    ((((uintptr_t)(addr)) & 0xFFFCU) | ((uint32_t)(val) << 16U))

#define ADI_REG_OVERRIDE(adiNo, addr, val) \
    (2U | ((uint32_t)(val) << 16U) | \
     (((uint32_t)(addr) & 0x3FU) << 24U) | \
     (((adiNo) ? 1U : 0U) << 31U))

#define ADI_HALFREG_OVERRIDE(adiNo, addr, mask, val) \
    (2U | ((uint32_t)ADI_VAL_MASK((addr), (mask), (val)) << 16U) | \
     (((uint32_t)(addr) & 0x3FU) << 24U) | (1U << 30U) | \
     (((adiNo) ? 1U : 0U) << 31U))

#define HW32_ARRAY_OVERRIDE(addr, length) \
    (1U | (((uintptr_t)(addr)) & 0xFFFCU) | \
     ((uint32_t)(length) << 16U) | (1U << 30U))

#define MCE_RFE_OVERRIDE(bMceRam, mceRomBank, mceMode, bRfeRam, rfeRomBank, rfeMode) \
    (7U | ((uint32_t)(!!(bMceRam)) << 8U) | \
     (((uint32_t)(mceRomBank) & 0x07U) << 9U) | \
     ((uint32_t)(!!(bRfeRam)) << 12U) | \
     (((uint32_t)(rfeRomBank) & 0x07U) << 13U) | \
     (((uint32_t)(mceMode) & 0x00FFU) << 16U) | \
     (((uint32_t)(rfeMode) & 0x00FFU) << 24U))

#define END_OVERRIDE                    0xFFFFFFFFU

#define ERROR_NO_SETUP                  0x0807U                                /* Radio setup missing */
#define ERROR_NO_FS                     0x0808U                                /* Synth not configured */
#define ERROR_SYNTH_PROG                0x0809U                                /* Synth calibration failed */

#endif                                                                         /* TEST_CC13X0_DRIVERLIB_RF_MAILBOX_H */
