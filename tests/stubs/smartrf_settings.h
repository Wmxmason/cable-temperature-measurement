#ifndef TEST_SMARTRF_SETTINGS_H
#define TEST_SMARTRF_SETTINGS_H

#include <stdint.h>
#include <ti/drivers/rf/RF.h>

extern RF_Mode RF_prop;
extern rfc_CMD_PROP_RADIO_DIV_SETUP_t RF_cmdPropRadioDivSetup;
extern rfc_CMD_FS_t RF_cmdFs;
extern rfc_CMD_PROP_TX_t RF_cmdPropTx;
extern rfc_CMD_PROP_RX_t RF_cmdPropRx;
extern rfc_CMD_PROP_RX_SNIFF_t RF_cmdPropRxSniff;
extern uint32_t pOverrides[];

#endif                                                                         /* TEST_SMARTRF_SETTINGS_H */
