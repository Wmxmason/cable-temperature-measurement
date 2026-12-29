#ifndef TEST_TI_DRIVERS_RF_RF_H
#define TEST_TI_DRIVERS_RF_RF_H

#include <stdint.h>

typedef uint32_t ratmr_t;
typedef uint64_t RF_EventMask;
typedef int16_t RF_CmdHandle;

typedef struct
{
    uint8_t *pCurrEntry;
    uint8_t *pLastEntry;
} dataQueue_t;

typedef struct rfc_dataEntryGeneral_s
{
    uint8_t *pNextEntry;
    uint8_t status;
    struct
    {
        unsigned int type:2;
        unsigned int lenSz:2;
        unsigned int irqIntv:4;
    } config;
    uint16_t length;
    uint8_t data;
} rfc_dataEntryGeneral_t;

typedef struct rfc_radioOp_s rfc_radioOp_t;
struct rfc_radioOp_s
{
    uint16_t commandNo;
    uint16_t status;
    rfc_radioOp_t *pNextOp;
    ratmr_t startTime;
    struct
    {
        unsigned int triggerType:4;
        unsigned int bEnaCmd:1;
        unsigned int triggerNo:2;
        unsigned int pastTrig:1;
    } startTrigger;
    struct
    {
        unsigned int rule:4;
        unsigned int nSkip:4;
    } condition;
};

typedef rfc_radioOp_t RF_Op;

typedef struct
{
    uint16_t commandNo;
    uint16_t status;
    rfc_radioOp_t *pNextOp;
    ratmr_t startTime;
    struct
    {
        unsigned int triggerType:4;
        unsigned int bEnaCmd:1;
        unsigned int triggerNo:2;
        unsigned int pastTrig:1;
    } startTrigger;
    struct
    {
        unsigned int rule:4;
        unsigned int nSkip:4;
    } condition;
    uint16_t frequency;
    uint16_t fractFreq;
    struct
    {
        unsigned int bTxMode:1;
        unsigned int refFreq:6;
    } synthConf;
    uint8_t __dummy0;
    uint8_t __dummy1;
    uint8_t __dummy2;
    uint16_t __dummy3;
} rfc_CMD_FS_t;

typedef struct
{
    uint16_t commandNo;
    uint16_t status;
    rfc_radioOp_t *pNextOp;
    ratmr_t startTime;
    struct
    {
        unsigned int triggerType:4;
        unsigned int bEnaCmd:1;
        unsigned int triggerNo:2;
        unsigned int pastTrig:1;
    } startTrigger;
    struct
    {
        unsigned int rule:4;
        unsigned int nSkip:4;
    } condition;
    struct
    {
        unsigned int modType:3;
        unsigned int deviation:13;
    } modulation;
    struct
    {
        unsigned int preScale:4;
        unsigned int :4;
        unsigned int rateWord:21;
        unsigned int decimMode:3;
    } symbolRate;
    uint8_t rxBw;
    struct
    {
        unsigned int nPreamBytes:6;
        unsigned int preamMode:2;
    } preamConf;
    struct
    {
        unsigned int nSwBits:6;
        unsigned int bBitReversal:1;
        unsigned int bMsbFirst:1;
        unsigned int fecMode:4;
        unsigned int :1;
        unsigned int whitenMode:3;
    } formatConf;
    struct
    {
        unsigned int frontEndMode:3;
        unsigned int biasMode:1;
        unsigned int analogCfgMode:6;
        unsigned int bNoFsPowerUp:1;
    } config;
    uint16_t txPower;
    uint32_t *pRegOverride;
    uint16_t centerFreq;
    int16_t intFreq;
    uint8_t loDivider;
} rfc_CMD_PROP_RADIO_DIV_SETUP_t;

typedef struct
{
    uint16_t commandNo;
    uint16_t status;
    rfc_radioOp_t *pNextOp;
    ratmr_t startTime;
    struct
    {
        unsigned int triggerType:4;
        unsigned int bEnaCmd:1;
        unsigned int triggerNo:2;
        unsigned int pastTrig:1;
    } startTrigger;
    struct
    {
        unsigned int rule:4;
        unsigned int nSkip:4;
    } condition;
    struct
    {
        unsigned int bFsOff:1;
        unsigned int :2;
        unsigned int bUseCrc:1;
        unsigned int bVarLen:1;
    } pktConf;
    uint8_t pktLen;
    uint32_t syncWord;
    uint8_t *pPkt;
} rfc_CMD_PROP_TX_t;

typedef struct
{
    uint16_t commandNo;
    uint16_t status;
    rfc_radioOp_t *pNextOp;
    ratmr_t startTime;
    struct
    {
        unsigned int triggerType:4;
        unsigned int bEnaCmd:1;
        unsigned int triggerNo:2;
        unsigned int pastTrig:1;
    } startTrigger;
    struct
    {
        unsigned int rule:4;
        unsigned int nSkip:4;
    } condition;
    struct
    {
        unsigned int bFsOff:1;
        unsigned int :2;
        unsigned int bUseCrc:1;
        unsigned int bCrcIncSw:1;
        unsigned int bCrcIncHdr:1;
    } pktConf;
    uint8_t numHdrBits;
    uint16_t pktLen;
    struct
    {
        unsigned int bExtTxTrig:1;
        unsigned int inputMode:2;
        unsigned int source:5;
    } startConf;
    struct
    {
        unsigned int triggerType:4;
        unsigned int bEnaCmd:1;
        unsigned int triggerNo:2;
        unsigned int pastTrig:1;
    } preTrigger;
    ratmr_t preTime;
    uint32_t syncWord;
    uint8_t *pPkt;
} rfc_CMD_PROP_TX_ADV_t;

typedef struct
{
    uint16_t commandNo;
    uint16_t status;
    rfc_radioOp_t *pNextOp;
    ratmr_t startTime;
    struct
    {
        unsigned int triggerType:4;
        unsigned int bEnaCmd:1;
        unsigned int triggerNo:2;
        unsigned int pastTrig:1;
    } startTrigger;
    struct
    {
        unsigned int rule:4;
        unsigned int nSkip:4;
    } condition;
    struct
    {
        unsigned int bFsOff:1;
        unsigned int bRepeatOk:1;
        unsigned int bRepeatNok:1;
        unsigned int bUseCrc:1;
        unsigned int bVarLen:1;
        unsigned int bChkAddress:1;
        unsigned int endType:1;
        unsigned int filterOp:1;
    } pktConf;
    struct
    {
        unsigned int bAutoFlushIgnored:1;
        unsigned int bAutoFlushCrcErr:1;
        unsigned int :1;
        unsigned int bIncludeHdr:1;
        unsigned int bIncludeCrc:1;
        unsigned int bAppendRssi:1;
        unsigned int bAppendTimestamp:1;
        unsigned int bAppendStatus:1;
    } rxConf;
    uint32_t syncWord;
    uint8_t maxPktLen;
    uint8_t address0;
    uint8_t address1;
    struct
    {
        unsigned int triggerType:4;
        unsigned int bEnaCmd:1;
        unsigned int triggerNo:2;
        unsigned int pastTrig:1;
    } endTrigger;
    ratmr_t endTime;
    dataQueue_t *pQueue;
    uint8_t *pOutput;
} rfc_CMD_PROP_RX_t;

typedef struct
{
    uint16_t commandNo;
    uint16_t status;
    rfc_radioOp_t *pNextOp;
    ratmr_t startTime;
    struct
    {
        unsigned int triggerType:4;
        unsigned int bEnaCmd:1;
        unsigned int triggerNo:2;
        unsigned int pastTrig:1;
    } startTrigger;
    struct
    {
        unsigned int rule:4;
        unsigned int nSkip:4;
    } condition;
    struct
    {
        unsigned int bFsOff:1;
        unsigned int bRepeatOk:1;
        unsigned int bRepeatNok:1;
        unsigned int bUseCrc:1;
        unsigned int bVarLen:1;
        unsigned int bChkAddress:1;
        unsigned int endType:1;
        unsigned int filterOp:1;
    } pktConf;
    struct
    {
        unsigned int bAutoFlushIgnored:1;
        unsigned int bAutoFlushCrcErr:1;
        unsigned int :1;
        unsigned int bIncludeHdr:1;
        unsigned int bIncludeCrc:1;
        unsigned int bAppendRssi:1;
        unsigned int bAppendTimestamp:1;
        unsigned int bAppendStatus:1;
    } rxConf;
    uint32_t syncWord;
    uint8_t maxPktLen;
    uint8_t address0;
    uint8_t address1;
    struct
    {
        unsigned int triggerType:4;
        unsigned int bEnaCmd:1;
        unsigned int triggerNo:2;
        unsigned int pastTrig:1;
    } endTrigger;
    ratmr_t endTime;
    dataQueue_t *pQueue;
    uint8_t *pOutput;
    struct
    {
        unsigned int bEnaRssi:1;
        unsigned int bEnaCorr:1;
        unsigned int operation:1;
        unsigned int busyOp:1;
        unsigned int idleOp:1;
        unsigned int timeoutRes:1;
    } csConf;
    int8_t rssiThr;
    uint8_t numRssiIdle;
    uint8_t numRssiBusy;
    uint16_t corrPeriod;
    struct
    {
        unsigned int numCorrInv:4;
        unsigned int numCorrBusy:4;
    } corrConfig;
    struct
    {
        unsigned int triggerType:4;
        unsigned int bEnaCmd:1;
        unsigned int triggerNo:2;
        unsigned int pastTrig:1;
    } csEndTrigger;
    ratmr_t csEndTime;
} rfc_CMD_PROP_RX_SNIFF_t;

typedef struct
{
    uint16_t commandNo;
    uint16_t status;
    rfc_radioOp_t *pNextOp;
    ratmr_t startTime;
    struct
    {
        unsigned int triggerType:4;
        unsigned int bEnaCmd:1;
        unsigned int triggerNo:2;
        unsigned int pastTrig:1;
    } startTrigger;
    struct
    {
        unsigned int rule:4;
        unsigned int nSkip:4;
    } condition;
    struct
    {
        unsigned int bFsOffIdle:1;
        unsigned int bFsOffBusy:1;
    } csFsConf;
    uint8_t __dummy0;
    struct
    {
        unsigned int bEnaRssi:1;
        unsigned int bEnaCorr:1;
        unsigned int operation:1;
        unsigned int busyOp:1;
        unsigned int idleOp:1;
        unsigned int timeoutRes:1;
    } csConf;
    int8_t rssiThr;
    uint8_t numRssiIdle;
    uint8_t numRssiBusy;
    uint16_t corrPeriod;
    struct
    {
        unsigned int numCorrInv:4;
        unsigned int numCorrBusy:4;
    } corrConfig;
    struct
    {
        unsigned int triggerType:4;
        unsigned int bEnaCmd:1;
        unsigned int triggerNo:2;
        unsigned int pastTrig:1;
    } csEndTrigger;
    ratmr_t csEndTime;
} rfc_CMD_PROP_CS_t;

typedef struct
{
    uint16_t nRxOk;
    uint16_t nRxNok;
    uint8_t nRxIgnored;
    uint8_t nRxStopped;
    uint8_t nRxBufFull;
    int8_t lastRssi;
    ratmr_t timeStamp;
} rfc_propRxOutput_t;

typedef struct
{
    uint8_t rfMode;
    void (*cpePatchFxn)(void);
    void (*mcePatchFxn)(void);
    void (*rfePatchFxn)(void);
} RF_Mode;

typedef union
{
    rfc_CMD_PROP_RADIO_DIV_SETUP_t prop_div;
} RF_RadioSetup;

typedef struct
{
    unsigned int unused;
} RF_Object;

typedef RF_Object *RF_Handle;

typedef struct
{
    uint32_t nInactivityTimeout;
    uint32_t nPowerUpDuration;
    uint16_t nPowerUpDurationMargin;
} RF_Params;

typedef enum
{
    RF_PriorityNormal = 0,
    RF_PriorityHigh = 1,
    RF_PriorityHighest = 2
} RF_Priority;

typedef void (*RF_Callback)(RF_Handle h, RF_CmdHandle ch, RF_EventMask e);

#define CMD_FS                    0x0803U
#define CMD_PROP_TX               0x3801U
#define CMD_PROP_RX               0x3802U
#define CMD_PROP_TX_ADV           0x3803U
#define CMD_PROP_CS               0x3805U
#define CMD_PROP_RADIO_DIV_SETUP  0x3807U
#define CMD_PROP_RX_SNIFF         0x3808U

#define TRIG_NOW                  0U
#define TRIG_NEVER                1U
#define TRIG_ABSTIME              2U
#define TRIG_REL_SUBMIT           3U
#define TRIG_REL_START            4U
#define TRIG_REL_PREVSTART        5U
#define TRIG_REL_FIRSTSTART       6U
#define TRIG_REL_PREVEND          7U
#define TRIG_PAST_BM              0x80U

#define COND_ALWAYS               0U
#define COND_NEVER                1U
#define COND_STOP_ON_FALSE        2U
#define COND_STOP_ON_TRUE         3U

#define DONE_OK                   0x0400U
#define DONE_TIMEOUT              0x0403U
#define DONE_STOPPED              0x0404U
#define DONE_ABORT                0x0405U

#define DATA_ENTRY_PENDING        0U
#define DATA_ENTRY_ACTIVE         1U
#define DATA_ENTRY_BUSY           2U
#define DATA_ENTRY_FINISHED       3U
#define DATA_ENTRY_UNFINISHED     4U

#define RF_MODE_PROPRIETARY_SUB_1 0x00U

void RF_Params_init(RF_Params *params);
RF_Handle RF_open(RF_Object *pObj,
                  RF_Mode *pRfMode,
                  RF_RadioSetup *pRadioSetup,
                  RF_Params *params);
void RF_close(RF_Handle h);
void RF_yield(RF_Handle h);
RF_EventMask RF_runCmd(RF_Handle h,
                       RF_Op *pOp,
                       RF_Priority ePri,
                       RF_Callback pCb,
                       RF_EventMask bmEvent);
uint32_t RF_getCurrentTime(void);

#endif                                                                         /* TEST_TI_DRIVERS_RF_RF_H */
