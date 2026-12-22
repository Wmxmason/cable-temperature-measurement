#include <stddef.h>
#include <string.h>

#include <ti/devices/DeviceFamily.h>
#include DeviceFamily_constructPath(driverlib/rf_prop_mailbox.h)
#include <ti/drivers/rf/RF.h>

#include "RFQueue.h"
#include "rf_link.h"
#include "smartrf_settings.h"

#define RF_LINK_NUM_DATA_ENTRIES    2U
/* 数据项附加字节：1B 长度头(bIncludeHdr) + 1B RSSI(bAppendRssi) + 1B 状态(bAppendStatus)。 */
#define RF_LINK_NUM_APPENDED_BYTES  3U
/* 4 MHz RAT 时钟：1 ms = 4000 ticks；上限 500 s 以避免 32 位乘法溢出及跨半量程。 */
#define RF_LINK_RAT_TICKS_PER_MS    4000U
#define RF_LINK_MAX_TIMEOUT_MS      500000U

typedef struct
{
    uint16_t frequency;
    uint16_t fract_freq;
} rf_link_channel_t;

static const rf_link_channel_t rf_link_channels[RF_LINK_CHANNEL_COUNT] = {
    { .frequency = 433U, .fract_freq = 0x3333U },                              /* ch 0: 433.20 MHz */
    { .frequency = 433U, .fract_freq = 0x999AU },                              /* ch 1: 433.60 MHz */
    { .frequency = 434U, .fract_freq = 0x0000U },                              /* ch 2: 434.00 MHz */
    { .frequency = 434U, .fract_freq = 0x6666U }                               /* ch 3: 434.40 MHz */
};

static RF_Object rf_object;
static RF_Handle rf_handle;
static dataQueue_t rx_data_queue;

/* RF Core 要求接收数据项缓冲区按 4 字节对齐。 */
#if defined(__TI_COMPILER_VERSION__)
#pragma DATA_ALIGN(rx_data_entry_buffer, 4);
static uint8_t rx_data_entry_buffer[RF_QUEUE_DATA_ENTRY_BUFFER_SIZE(RF_LINK_NUM_DATA_ENTRIES,
                                                                    RF_LINK_MAX_PAYLOAD,
                                                                    RF_LINK_NUM_APPENDED_BYTES)];
#elif defined(__IAR_SYSTEMS_ICC__)
#pragma data_alignment = 4
static uint8_t rx_data_entry_buffer[RF_QUEUE_DATA_ENTRY_BUFFER_SIZE(RF_LINK_NUM_DATA_ENTRIES,
                                                                    RF_LINK_MAX_PAYLOAD,
                                                                    RF_LINK_NUM_APPENDED_BYTES)];
#elif defined(__GNUC__)
static uint8_t rx_data_entry_buffer[RF_QUEUE_DATA_ENTRY_BUFFER_SIZE(RF_LINK_NUM_DATA_ENTRIES,
                                                                    RF_LINK_MAX_PAYLOAD,
                                                                    RF_LINK_NUM_APPENDED_BYTES)]
    __attribute__((aligned(4)));
#else
#error "Unsupported compiler"
#endif

bool rf_link_init(void)
{
    RF_Params rf_params;
    RF_Handle handle;

    if (rf_handle != NULL)
    {
        return true;
    }

    if (RFQueue_defineQueue(&rx_data_queue,
                            rx_data_entry_buffer,
                            (uint16_t)sizeof(rx_data_entry_buffer),
                            RF_LINK_NUM_DATA_ENTRIES,
                            RF_LINK_MAX_PAYLOAD + RF_LINK_NUM_APPENDED_BYTES) != 0U)
    {
        return false;
    }

    RF_cmdPropRx.pQueue = &rx_data_queue;
    RF_cmdPropRx.rxConf.bAutoFlushIgnored = 1U;
    RF_cmdPropRx.rxConf.bAutoFlushCrcErr = 1U;
    RF_cmdPropRx.rxConf.bIncludeHdr = 1U;
    RF_cmdPropRx.rxConf.bIncludeCrc = 0U;
    RF_cmdPropRx.rxConf.bAppendRssi = 1U;
    RF_cmdPropRx.rxConf.bAppendTimestamp = 0U;
    RF_cmdPropRx.rxConf.bAppendStatus = 1U;
    RF_cmdPropRx.pktConf.bRepeatOk = 0U;
    RF_cmdPropRx.pktConf.bRepeatNok = 1U;
    RF_cmdPropRx.maxPktLen = RF_LINK_MAX_PAYLOAD;

    RF_Params_init(&rf_params);
    handle = RF_open(&rf_object,
                     &RF_prop,
                     (RF_RadioSetup *)&RF_cmdPropRadioDivSetup,
                     &rf_params);
    if (handle == NULL)
    {
        return false;
    }

    rf_handle = handle;
    return true;
}

bool rf_link_is_initialized(void)
{
    return (rf_handle != NULL);
}

void rf_link_yield(void)
{
    if (rf_handle != NULL)
    {
        RF_yield(rf_handle);
    }
}

bool rf_link_set_channel(uint8_t ch)
{
    if (rf_handle == NULL || ch >= RF_LINK_CHANNEL_COUNT)
    {
        return false;
    }

    RF_cmdFs.status = 0U;
    RF_cmdFs.startTrigger.triggerType = TRIG_NOW;
    RF_cmdFs.frequency = rf_link_channels[ch].frequency;
    RF_cmdFs.fractFreq = rf_link_channels[ch].fract_freq;

    (void)RF_runCmd(rf_handle,
                    (RF_Op *)&RF_cmdFs,
                    RF_PriorityNormal,
                    NULL,
                    0U);

    return (RF_cmdFs.status == DONE_OK);
}

bool rf_link_send(const uint8_t *payload,
                  uint8_t len)
{
    if (rf_handle == NULL || payload == NULL ||
        len == 0U || len > RF_LINK_MAX_PAYLOAD)
    {
        return false;
    }

    RF_cmdPropTx.status = 0U;
    RF_cmdPropTx.pktLen = len;
    RF_cmdPropTx.pPkt = (uint8_t *)payload;
    RF_cmdPropTx.startTrigger.triggerType = TRIG_NOW;

    (void)RF_runCmd(rf_handle,
                    (RF_Op *)&RF_cmdPropTx,
                    RF_PriorityNormal,
                    NULL,
                    0U);

    return (RF_cmdPropTx.status == PROP_DONE_OK);
}

int rf_link_recv(uint8_t *buf,
                 uint8_t max_len,
                 uint32_t timeout_ms,
                 int8_t *rssi_dbm)
{
    rfc_dataEntryGeneral_t *entry;
    const uint8_t *data;
    uint8_t pkt_len;
    uint16_t status;

    if (rf_handle == NULL || buf == NULL || max_len == 0U ||
        timeout_ms == 0U || timeout_ms > RF_LINK_MAX_TIMEOUT_MS)
    {
        return -1;
    }

    RF_cmdPropRx.status = 0U;
    RF_cmdPropRx.startTrigger.triggerType = TRIG_NOW;
    RF_cmdPropRx.endTrigger.triggerType = TRIG_REL_START;
    RF_cmdPropRx.endTime = timeout_ms * RF_LINK_RAT_TICKS_PER_MS;

    (void)RF_runCmd(rf_handle,
                    (RF_Op *)&RF_cmdPropRx,
                    RF_PriorityNormal,
                    NULL,
                    0U);

    status = RF_cmdPropRx.status;
    if (status == PROP_DONE_OK)
    {
        entry = RFQueue_getDataEntry();
        if (entry == NULL || entry->status != DATA_ENTRY_FINISHED)
        {
            return -1;
        }

        data = (const uint8_t *)&entry->data;
        pkt_len = data[0];
        if (pkt_len > RF_LINK_MAX_PAYLOAD || pkt_len > max_len)
        {
            (void)RFQueue_nextEntry();
            return -1;
        }

        if (pkt_len > 0U)
        {
            memcpy(buf,
                   &data[1],
                   pkt_len);
        }

        if (rssi_dbm != NULL)
        {
            *rssi_dbm = (int8_t)data[1U + pkt_len];
        }

        (void)RFQueue_nextEntry();
        return (int)pkt_len;
    }

    if (status == PROP_DONE_RXTIMEOUT)
    {
        return 0;
    }

    entry = RFQueue_getDataEntry();
    if (entry != NULL && entry->status == DATA_ENTRY_FINISHED)
    {
        (void)RFQueue_nextEntry();
    }

    return -1;
}
