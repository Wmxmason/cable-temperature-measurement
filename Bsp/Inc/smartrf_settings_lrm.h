#ifndef SMARTRF_SETTINGS_LRM_H
#define SMARTRF_SETTINGS_LRM_H

#include <ti/devices/DeviceFamily.h>
#include DeviceFamily_constructPath(driverlib/rf_mailbox.h)
#include DeviceFamily_constructPath(driverlib/rf_common_cmd.h)
#include DeviceFamily_constructPath(driverlib/rf_prop_cmd.h)
#include <ti/drivers/rf/RF.h>

/*
 * CC1310 433 MHz 5 kbps SimpleLink Long Range (SL-LRM) 参数基线：
 * 源自 TI SimpleLink CC13x0 SDK 4.20.02.07 CC1350_LAUNCHXL_433
 * smartrf_settings_predefined.c，发射功率按自制板差分外偏置 10 dBm 对齐。
 */
#define SMARTRF_LRM_SYNC_WORD           0x930B51DEU                            /* 32 位同步字 */
#define SMARTRF_LRM_TX_POWER_10DBM      0x46CBU                                /* 10 dBm（无 FORCE_VDDR_HH） */
#define SMARTRF_LRM_MAX_PKT_LEN         100U                                   /* 覆盖 V3.0 最大载荷（B） */
#define SMARTRF_LRM_SYMBOL_RATE_SPS     20000U                                 /* 码片速率（sps，DSSS SF=2 -> 5 kbps） */
#define SMARTRF_LRM_PREAM_BYTES         2U                                     /* 前导字节数（SL-LRM 标准值） */

/* TI-RTOS 射频模式对象（SL-LRM）。 */
extern RF_Mode RF_prop_sl_lr;

/* 射频核命令结构体（SL-LRM）。 */
extern rfc_CMD_PROP_RADIO_DIV_SETUP_t RF_cmdPropRadioDivSetup_sl_lr;
extern rfc_CMD_FS_t RF_cmdFs_sl_lr;
extern rfc_CMD_PROP_TX_t RF_cmdPropTx_sl_lr;
extern rfc_CMD_PROP_RX_t RF_cmdPropRx_sl_lr;

/* 射频核寄存器覆盖表（433 MHz div10 + DSSS SF=2 + -2 dB RSSI 偏置）。 */
extern uint32_t pOverrides_sl_lr[];

#endif                                                                         /* SMARTRF_SETTINGS_LRM_H */
