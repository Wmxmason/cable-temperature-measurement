#ifndef TEST_TI_DEVICES_CC13X0_DRIVERLIB_RF_PROP_MAILBOX_H
#define TEST_TI_DEVICES_CC13X0_DRIVERLIB_RF_PROP_MAILBOX_H

#define PROP_DONE_OK            0x3400U
#define PROP_DONE_RXTIMEOUT     0x3401U
#define PROP_DONE_BREAK         0x3402U
#define PROP_DONE_ENDED         0x3403U
#define PROP_DONE_STOPPED       0x3404U
#define PROP_DONE_ABORT         0x3405U
#define PROP_DONE_RXERR         0x3406U
#define PROP_DONE_IDLE          0x3407U
#define PROP_DONE_BUSY          0x3408U
#define PROP_DONE_IDLETIMEOUT   0x3409U
#define PROP_DONE_BUSYTIMEOUT   0x340AU

#define PROP_ERROR_PAR          0x3800U
#define PROP_ERROR_RXBUF        0x3801U
#define PROP_ERROR_RXFULL       0x3802U
#define PROP_ERROR_NO_SETUP     0x3803U
#define PROP_ERROR_NO_FS        0x3804U
#define PROP_ERROR_RXOVF        0x3805U
#define PROP_ERROR_TXUNF        0x3806U

#endif                                                                         /* TEST_TI_DEVICES_CC13X0_DRIVERLIB_RF_PROP_MAILBOX_H */
