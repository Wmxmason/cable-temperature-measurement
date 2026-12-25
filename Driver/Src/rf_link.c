#include <stddef.h>
#include <string.h>

#include <ti/devices/DeviceFamily.h>
#include DeviceFamily_constructPath(driverlib/rf_prop_mailbox.h)
#include <ti/drivers/rf/RF.h>

#include "RFQueue.h"
#include "rf_link.h"
#include "smartrf_settings.h"
#include "time_wrap.h"

#define RF_LINK_NUM_DATA_ENTRIES    2U
/*
 * 数据项附加字节：1B 长度头(bIncludeHdr) + 1B RSSI(bAppendRssi) +
 * 4B RAT 时间戳(bAppendTimestamp) + 1B 状态(bAppendStatus)，
 * 按 TI CC13x0 TRM 顺序排列且 bIncludeCrc = 0U。
 */
#define RF_LINK_NUM_APPENDED_BYTES  7U
/* 上限 500 s 以避免 32 位乘法溢出及跨半量程（RAT 换算宏见 rf_link.h）。 */
#define RF_LINK_MAX_TIMEOUT_MS          500000U
/*
 * 50 kbps (20 us/sym, 32-bit sync) 长前导嗅探与 TX_ADV 补偿参数，依据
 * TI SWCU117 §23.7.5.3.2 / §23.7.5.5 及 TI SDK rfWakeOnRadioRx.c /
 * cmd_prop_cs.rst：
 * - TX_ADV_STARTUP = 0.40 ms = 1600 ticks（TX 启动与 PA 爬坡补偿，配合 4 B
 *                    nPreamBytes 确保实际空中前导 >= 8.00 ms，约 8.32 ms）
 * - CORR_PERIOD    = (32 + 16) * 20 us * 4 = 3840 ticks (0.96 ms)
 * - CS_END         = 0.90 ms = 3600 ticks（较 3000 ticks 增加 150 us AGC/PQT
 *                    余量且仍小于 corrPeriod 3840 ticks；空闲信道无额外开销）
 * - RX_END         = 10.50 ms = 42000 ticks（覆盖 ~8.32~8.64 ms 前导 +
 *                    0.64 ms 同步字及余量）
 * - STEP           = 5.00 ms = 20000 ticks（全相位余量 >= 3.2 ms，且高于
 *                    TI RF 驱动 3.81 ms 步间断电阈值）
 */
#define RF_LINK_TX_ADV_STARTUP_TICKS    1600U
#define RF_LINK_SNIFF_CORR_PERIOD_TICKS 3840U
#define RF_LINK_SNIFF_CS_END_TICKS      3600U
#define RF_LINK_SNIFF_RX_END_TICKS      42000U
#define RF_LINK_SNIFF_STEP_TICKS        20000U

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
static rfc_propRxOutput_t rx_output;
static rfc_CMD_PROP_TX_ADV_t tx_adv_cmd;
static uint8_t tx_adv_buf[RF_LINK_MAX_PAYLOAD + 1U];
static rf_link_sniff_stats_t last_sniff_stats;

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

static uint32_t rf_link_read_u32_le(const uint8_t *src)
{
    return ((uint32_t)src[0]) |
           ((uint32_t)src[1] << 8U) |
           ((uint32_t)src[2] << 16U) |
           ((uint32_t)src[3] << 24U);
}

static void rf_link_drain_finished_entries(void)
{
    uint8_t i;
    rfc_dataEntryGeneral_t *entry;

    for (i = 0U; i < RF_LINK_NUM_DATA_ENTRIES; i++)
    {
        entry = RFQueue_getDataEntry();
        if (entry != NULL &&
            (entry->status == DATA_ENTRY_FINISHED ||
             entry->status == DATA_ENTRY_UNFINISHED))
        {
            (void)RFQueue_nextEntry();
        }
        else
        {
            break;
        }
    }
}

static int rf_link_extract_rx_entry(uint8_t *buf,
                                    uint8_t max_len,
                                    int8_t *rssi_dbm,
                                    uint32_t *rx_sfd_rat_tick)
{
    rfc_dataEntryGeneral_t *entry;
    const uint8_t *data;
    uint8_t pkt_len;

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

    if (rx_sfd_rat_tick != NULL)
    {
        *rx_sfd_rat_tick = rf_link_read_u32_le(&data[2U + pkt_len]);
    }

    (void)RFQueue_nextEntry();
    return (int)pkt_len;
}

static int rf_link_finish_rx_cmd(uint16_t status,
                                 uint8_t *buf,
                                 uint8_t max_len,
                                 int8_t *rssi_dbm,
                                 uint32_t *rx_sfd_rat_tick)
{
    rfc_dataEntryGeneral_t *entry;

    if (status == PROP_DONE_OK)
    {
        return rf_link_extract_rx_entry(buf,
                                        max_len,
                                        rssi_dbm,
                                        rx_sfd_rat_tick);
    }

    if (status == PROP_DONE_ENDED)
    {
        entry = RFQueue_getDataEntry();
        if (entry != NULL && entry->status == DATA_ENTRY_FINISHED)
        {
            return rf_link_extract_rx_entry(buf,
                                            max_len,
                                            rssi_dbm,
                                            rx_sfd_rat_tick);
        }

        rf_link_drain_finished_entries();
        return 0;
    }

    if (status == PROP_DONE_RXTIMEOUT)
    {
        rf_link_drain_finished_entries();
        return 0;
    }

    rf_link_drain_finished_entries();
    return -1;
}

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

    memset(&rx_output,
           0,
           sizeof(rx_output));
    memset(&last_sniff_stats,
           0,
           sizeof(last_sniff_stats));

    RF_cmdPropRx.pQueue = &rx_data_queue;
    RF_cmdPropRx.pOutput = (uint8_t *)&rx_output;
    RF_cmdPropRx.rxConf.bAutoFlushIgnored = 1U;
    RF_cmdPropRx.rxConf.bAutoFlushCrcErr = 1U;
    RF_cmdPropRx.rxConf.bIncludeHdr = 1U;
    RF_cmdPropRx.rxConf.bIncludeCrc = 0U;
    RF_cmdPropRx.rxConf.bAppendRssi = 1U;
    RF_cmdPropRx.rxConf.bAppendTimestamp = 1U;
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
    RF_cmdPropTx.pNextOp = NULL;
    RF_cmdPropTx.condition.rule = COND_NEVER;
    RF_cmdPropTx.pktConf.bFsOff = 0U;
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

uint32_t rf_link_get_rat_time(void)
{
    return RF_getCurrentTime();
}

int rf_link_recv_ts(uint8_t *buf,
                    uint8_t max_len,
                    uint32_t timeout_ms,
                    int8_t *rssi_dbm,
                    uint32_t *rx_sfd_rat_tick)
{
    if (rf_handle == NULL || buf == NULL || max_len == 0U ||
        timeout_ms == 0U || timeout_ms > RF_LINK_MAX_TIMEOUT_MS)
    {
        return -1;
    }

    rf_link_drain_finished_entries();

    RF_cmdPropRx.status = 0U;
    RF_cmdPropRx.pNextOp = NULL;
    RF_cmdPropRx.condition.rule = COND_NEVER;
    RF_cmdPropRx.pktConf.bFsOff = 0U;
    RF_cmdPropRx.startTrigger.triggerType = TRIG_NOW;
    RF_cmdPropRx.startTrigger.pastTrig = 0U;
    RF_cmdPropRx.endTrigger.triggerType = TRIG_REL_START;
    RF_cmdPropRx.endTime = timeout_ms * RF_LINK_RAT_TICKS_PER_MS;
    RF_cmdPropRx.pOutput = (uint8_t *)&rx_output;

    (void)RF_runCmd(rf_handle,
                    (RF_Op *)&RF_cmdPropRx,
                    RF_PriorityNormal,
                    NULL,
                    0U);

    return rf_link_finish_rx_cmd(RF_cmdPropRx.status,
                                 buf,
                                 max_len,
                                 rssi_dbm,
                                 rx_sfd_rat_tick);
}

int rf_link_recv(uint8_t *buf,
                 uint8_t max_len,
                 uint32_t timeout_ms,
                 int8_t *rssi_dbm)
{
    return rf_link_recv_ts(buf,
                           max_len,
                           timeout_ms,
                           rssi_dbm,
                           NULL);
}

int rf_link_tx_then_rx(const uint8_t *tx_payload,
                       uint8_t tx_len,
                       uint8_t *rx_buf,
                       uint8_t rx_max_len,
                       uint32_t rx_timeout_ms,
                       int8_t *rssi_dbm,
                       uint32_t *rx_sfd_rat_tick)
{
    uint16_t tx_status;
    uint16_t rx_status;

    if (rf_handle == NULL || tx_payload == NULL || tx_len == 0U ||
        tx_len > RF_LINK_MAX_PAYLOAD || rx_buf == NULL || rx_max_len == 0U ||
        rx_timeout_ms == 0U || rx_timeout_ms > RF_LINK_MAX_TIMEOUT_MS)
    {
        return -1;
    }

    rf_link_drain_finished_entries();

    RF_cmdPropTx.status = 0U;
    RF_cmdPropTx.pktLen = tx_len;
    RF_cmdPropTx.pPkt = (uint8_t *)tx_payload;
    RF_cmdPropTx.pktConf.bFsOff = 0U;
    RF_cmdPropTx.startTrigger.triggerType = TRIG_NOW;
    RF_cmdPropTx.startTrigger.pastTrig = 0U;
    RF_cmdPropTx.pNextOp = (rfc_radioOp_t *)&RF_cmdPropRx;
    RF_cmdPropTx.condition.rule = COND_STOP_ON_FALSE;

    RF_cmdPropRx.status = 0U;
    RF_cmdPropRx.pNextOp = NULL;
    RF_cmdPropRx.condition.rule = COND_NEVER;
    RF_cmdPropRx.pktConf.bFsOff = 0U;
    RF_cmdPropRx.startTrigger.triggerType = TRIG_NOW;
    RF_cmdPropRx.startTrigger.pastTrig = 0U;
    RF_cmdPropRx.endTrigger.triggerType = TRIG_REL_PREVEND;
    RF_cmdPropRx.endTime = rx_timeout_ms * RF_LINK_RAT_TICKS_PER_MS;
    RF_cmdPropRx.pOutput = (uint8_t *)&rx_output;

    (void)RF_runCmd(rf_handle,
                    (RF_Op *)&RF_cmdPropTx,
                    RF_PriorityNormal,
                    NULL,
                    0U);

    RF_cmdPropTx.pNextOp = NULL;
    RF_cmdPropTx.condition.rule = COND_NEVER;
    RF_cmdPropRx.endTrigger.triggerType = TRIG_REL_START;

    tx_status = RF_cmdPropTx.status;
    rx_status = RF_cmdPropRx.status;
    if (tx_status != PROP_DONE_OK)
    {
        rf_link_drain_finished_entries();
        return -1;
    }

    return rf_link_finish_rx_cmd(rx_status,
                                 rx_buf,
                                 rx_max_len,
                                 rssi_dbm,
                                 rx_sfd_rat_tick);
}

bool rf_link_send_long_preamble(const uint8_t *payload,
                                uint8_t len,
                                uint16_t preamble_ms)
{
    if (rf_handle == NULL || payload == NULL || len == 0U ||
        len > RF_LINK_MAX_PAYLOAD || preamble_ms == 0U ||
        preamble_ms > RF_LINK_MAX_PREAMBLE_MS)
    {
        return false;
    }

    memset(&tx_adv_cmd,
           0,
           sizeof(tx_adv_cmd));
    tx_adv_cmd.commandNo = CMD_PROP_TX_ADV;
    tx_adv_cmd.status = 0U;
    tx_adv_cmd.pNextOp = NULL;
    tx_adv_cmd.startTrigger.triggerType = TRIG_NOW;
    tx_adv_cmd.condition.rule = COND_NEVER;
    tx_adv_cmd.pktConf.bFsOff = 0U;
    tx_adv_cmd.pktConf.bUseCrc = 1U;
    tx_adv_cmd.numHdrBits = 0U;
    tx_adv_cmd.pktLen = (uint16_t)((uint16_t)len + 1U);
    tx_adv_cmd.preTrigger.triggerType = TRIG_REL_START;
    tx_adv_cmd.preTime = ((uint32_t)preamble_ms * RF_LINK_RAT_TICKS_PER_MS) +
                         RF_LINK_TX_ADV_STARTUP_TICKS;
    tx_adv_cmd.syncWord = RF_cmdPropTx.syncWord;

    tx_adv_buf[0] = len;
    memcpy(&tx_adv_buf[1],
           payload,
           len);
    tx_adv_cmd.pPkt = tx_adv_buf;

    (void)RF_runCmd(rf_handle,
                    (RF_Op *)&tx_adv_cmd,
                    RF_PriorityNormal,
                    NULL,
                    0U);

    return (tx_adv_cmd.status == PROP_DONE_OK);
}

void rf_link_get_last_sniff_stats(rf_link_sniff_stats_t *stats)
{
    if (stats != NULL)
    {
        *stats = last_sniff_stats;
    }
}

int rf_link_rx_sniff(uint8_t *buf,
                     uint8_t max_len,
                     uint32_t window_ms,
                     int8_t rssi_thr_dbm,
                     int8_t *rssi_dbm,
                     uint32_t *rx_sfd_rat_tick)
{
    uint32_t window_start;
    uint32_t window_end;
    uint32_t next_start;
    uint32_t now;
    uint16_t status;
    rfc_dataEntryGeneral_t *entry;
    int ret;

    if (rf_handle == NULL || buf == NULL || max_len == 0U ||
        window_ms == 0U || window_ms > RF_LINK_MAX_TIMEOUT_MS)
    {
        return -1;
    }

    memset(&last_sniff_stats,
           0,
           sizeof(last_sniff_stats));
    rf_link_drain_finished_entries();

    memset(&RF_cmdPropRxSniff,
           0,
           sizeof(RF_cmdPropRxSniff));
    memcpy(&RF_cmdPropRxSniff,
           &RF_cmdPropRx,
           sizeof(rfc_CMD_PROP_RX_t));

    RF_cmdPropRxSniff.commandNo = CMD_PROP_RX_SNIFF;
    RF_cmdPropRxSniff.pNextOp = NULL;
    RF_cmdPropRxSniff.condition.rule = COND_NEVER;
    RF_cmdPropRxSniff.pktConf.bFsOff = 0U;
    RF_cmdPropRxSniff.pktConf.bRepeatOk = 0U;
    RF_cmdPropRxSniff.pktConf.bRepeatNok = 1U;
    RF_cmdPropRxSniff.pQueue = &rx_data_queue;
    RF_cmdPropRxSniff.pOutput = (uint8_t *)&rx_output;
    RF_cmdPropRxSniff.maxPktLen = RF_LINK_MAX_PAYLOAD;

    /*
     * busyOp = 1：RSSI 与 PQT 双双确认前导后停止 CS 评估，避免前导转同步字
     * 瞬态 AGC/衰落误中止（由 endTime = 10.50 ms 兜底）；numRssiIdle = 2：
     * 依据 TI SDK cmd_prop_cs.rst，> -50 dBm 时首个 Rssi_0 可能偏差，双采样
     * 仅增加约 68 us 空闲耗时。
     */
    RF_cmdPropRxSniff.csConf.bEnaRssi = 1U;
    RF_cmdPropRxSniff.csConf.bEnaCorr = 1U;
    RF_cmdPropRxSniff.csConf.operation = 1U;
    RF_cmdPropRxSniff.csConf.busyOp = 1U;
    RF_cmdPropRxSniff.csConf.idleOp = 1U;
    RF_cmdPropRxSniff.csConf.timeoutRes = 1U;
    RF_cmdPropRxSniff.rssiThr = rssi_thr_dbm;
    RF_cmdPropRxSniff.numRssiIdle = 2U;
    RF_cmdPropRxSniff.numRssiBusy = 1U;
    RF_cmdPropRxSniff.corrPeriod = RF_LINK_SNIFF_CORR_PERIOD_TICKS;
    RF_cmdPropRxSniff.corrConfig.numCorrInv = 1U;
    RF_cmdPropRxSniff.corrConfig.numCorrBusy = 1U;
    RF_cmdPropRxSniff.csEndTrigger.triggerType = TRIG_REL_START;
    RF_cmdPropRxSniff.csEndTrigger.pastTrig = 0U;
    RF_cmdPropRxSniff.csEndTime = RF_LINK_SNIFF_CS_END_TICKS;
    RF_cmdPropRxSniff.endTrigger.triggerType = TRIG_REL_START;
    RF_cmdPropRxSniff.endTrigger.pastTrig = 0U;
    RF_cmdPropRxSniff.endTime = RF_LINK_SNIFF_RX_END_TICKS;
    RF_cmdPropRxSniff.startTrigger.triggerType = TRIG_ABSTIME;
    RF_cmdPropRxSniff.startTrigger.pastTrig = 1U;

    window_start = RF_getCurrentTime();
    window_end = window_start + (window_ms * RF_LINK_RAT_TICKS_PER_MS);
    next_start = window_start;

    for (;;)
    {
        RF_cmdPropRxSniff.status = 0U;
        RF_cmdPropRxSniff.startTime = next_start;

        (void)RF_runCmd(rf_handle,
                        (RF_Op *)&RF_cmdPropRxSniff,
                        RF_PriorityNormal,
                        NULL,
                        0U);

        status = RF_cmdPropRxSniff.status;
        last_sniff_stats.total_steps++;
        last_sniff_stats.last_status = status;
        if (status == PROP_DONE_OK)
        {
            ret = rf_link_extract_rx_entry(buf,
                                           max_len,
                                           rssi_dbm,
                                           rx_sfd_rat_tick);
            if (ret >= 0)
            {
                last_sniff_stats.done_ok++;
            }
            else
            {
                last_sniff_stats.done_err++;
            }
            return ret;
        }

        if (status == PROP_DONE_ENDED)
        {
            entry = RFQueue_getDataEntry();
            if (entry != NULL && entry->status == DATA_ENTRY_FINISHED)
            {
                ret = rf_link_extract_rx_entry(buf,
                                               max_len,
                                               rssi_dbm,
                                               rx_sfd_rat_tick);
                if (ret >= 0)
                {
                    last_sniff_stats.done_ok++;
                }
                else
                {
                    last_sniff_stats.done_err++;
                }
                return ret;
            }

            last_sniff_stats.done_ended_empty++;
            rf_link_drain_finished_entries();
        }
        else if (status == PROP_DONE_IDLE)
        {
            last_sniff_stats.done_idle++;
            rf_link_drain_finished_entries();
        }
        else if (status == PROP_DONE_IDLETIMEOUT)
        {
            last_sniff_stats.done_idle_timeout++;
            rf_link_drain_finished_entries();
        }
        else if (status == PROP_DONE_RXTIMEOUT)
        {
            last_sniff_stats.done_rx_timeout++;
            rf_link_drain_finished_entries();
        }
        else
        {
            last_sniff_stats.done_err++;
            rf_link_drain_finished_entries();
            return -1;
        }

        now = RF_getCurrentTime();
        if (TIME_AFTER_EQ(now, window_end))
        {
            return 0;
        }

        next_start += RF_LINK_SNIFF_STEP_TICKS;
        if (TIME_AFTER_EQ(now, next_start))
        {
            next_start = now;
        }

        if (TIME_AFTER_EQ(next_start, window_end))
        {
            return 0;
        }
    }
}
