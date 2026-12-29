#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <ti/devices/DeviceFamily.h>
#include DeviceFamily_constructPath(driverlib/rf_prop_mailbox.h)
#include <ti/drivers/rf/RF.h>

#include "proto_v3.h"
#include "RFQueue.h"
#include "rf_link.h"
#include "smartrf_settings.h"
#include "time_wrap.h"

/* SmartRF global command and mode objects mocked for host unit testing. */
RF_Mode RF_prop;
rfc_CMD_PROP_RADIO_DIV_SETUP_t RF_cmdPropRadioDivSetup;
rfc_CMD_FS_t RF_cmdFs;
rfc_CMD_PROP_TX_t RF_cmdPropTx;
rfc_CMD_PROP_RX_t RF_cmdPropRx;
rfc_CMD_PROP_RX_SNIFF_t RF_cmdPropRxSniff;
uint32_t pOverrides[1];

#define MOCK_QUEUE_CAPACITY  2U

typedef struct
{
    uint8_t define_ret;
    uint32_t define_calls;
    uint8_t last_num_entries;
    uint16_t last_entry_len;
    uint16_t last_buf_len;
    uint32_t next_entry_calls;
    uint32_t get_entry_calls;
    uint8_t head;
    uint8_t *entries[MOCK_QUEUE_CAPACITY];
    uint8_t entry_count;
} mock_queue_state_t;

typedef struct
{
    bool open_should_fail;
    uint32_t open_calls;
    uint32_t params_init_calls;
    uint32_t yield_calls;
    RF_Handle last_yield_handle;
    uint32_t run_cmd_calls;
    uint16_t last_cmd_no;
    uint16_t next_cmd_status;
    uint16_t next_rx_status;
    uint32_t chain_tx_executed;
    uint32_t chain_rx_executed;
    bool inject_rx_on_run;
    uint8_t inject_pkt_len;
    uint8_t inject_payload[RF_LINK_MAX_PAYLOAD + 4U];
    int8_t inject_rssi;
    uint32_t inject_rat_tick;
    uint8_t inject_status_byte;
    uint8_t inject_entry_status;
    uint32_t mock_rat_time;
    rfc_radioOp_t *captured_tx_pnext;
    uint32_t captured_tx_pnext_nonzero;
    uint8_t captured_tx_cond_rule;
    uint8_t captured_tx_fs_off;
    uint8_t captured_tx_start_trig;
    uint8_t captured_tx_start_past;
    uint32_t captured_rx_pnext_nonzero;
    uint8_t captured_rx_cond_rule;
    uint8_t captured_rx_fs_off;
    uint8_t captured_rx_start_trig;
    uint8_t captured_rx_start_past;
    uint8_t captured_rx_end_trig;
    uint32_t captured_rx_end_time;
    uint8_t *captured_rx_poutput;
    rfc_CMD_PROP_TX_ADV_t captured_tx_adv;
    uint8_t captured_tx_adv_bytes[RF_LINK_MAX_PAYLOAD + 1U];
    rfc_CMD_PROP_RX_SNIFF_t captured_sniff;
    uint32_t sniff_script_len;
    uint32_t sniff_script_idx;
    uint16_t sniff_statuses[64];
    uint32_t sniff_dt_ticks[64];
    uint32_t sniff_default_dt;
    int32_t sniff_inject_at;
    uint32_t captured_sniff_starts[64];
    uint32_t captured_sniff_count;
} mock_rf_state_t;

static mock_queue_state_t g_q;
static mock_rf_state_t g_rf;
static uint8_t g_fake_entry_storage[MOCK_QUEUE_CAPACITY][160];

static void mock_reset_rf_commands(void)
{
    memset(&RF_prop, 0, sizeof(RF_prop));
    memset(&RF_cmdPropRadioDivSetup, 0, sizeof(RF_cmdPropRadioDivSetup));
    memset(&RF_cmdFs, 0, sizeof(RF_cmdFs));
    memset(&RF_cmdPropTx, 0, sizeof(RF_cmdPropTx));
    memset(&RF_cmdPropRx, 0, sizeof(RF_cmdPropRx));
    memset(&RF_cmdPropRxSniff, 0, sizeof(RF_cmdPropRxSniff));

    RF_cmdFs.commandNo = CMD_FS;
    RF_cmdPropTx.commandNo = CMD_PROP_TX;
    RF_cmdPropTx.syncWord = 0x930B51DEU;
    RF_cmdPropRx.commandNo = CMD_PROP_RX;
    RF_cmdPropRx.syncWord = 0x930B51DEU;
    RF_cmdPropRxSniff.commandNo = CMD_PROP_RX_SNIFF;
}

static void mock_reset_state(void)
{
    memset(&g_q, 0, sizeof(g_q));
    memset(&g_rf, 0, sizeof(g_rf));
    memset(g_fake_entry_storage, 0, sizeof(g_fake_entry_storage));
    g_q.entry_count = MOCK_QUEUE_CAPACITY;
    g_q.entries[0] = g_fake_entry_storage[0];
    g_q.entries[1] = g_fake_entry_storage[1];
}

static void mock_write_entry(uint8_t slot,
                             uint8_t entry_status,
                             uint8_t pkt_len,
                             const uint8_t *payload,
                             int8_t rssi,
                             uint32_t rat_tick,
                             uint8_t rx_status_byte)
{
    rfc_dataEntryGeneral_t *entry;
    uint8_t *data;

    assert(slot < MOCK_QUEUE_CAPACITY);
    entry = (rfc_dataEntryGeneral_t *)(void *)g_fake_entry_storage[slot];
    entry->status = entry_status;
    entry->length = (uint16_t)(RF_LINK_MAX_PAYLOAD + 7U);
    data = &entry->data;
    data[0] = pkt_len;
    if (pkt_len > 0U && payload != NULL)
    {
        memcpy(&data[1], payload, pkt_len);
    }
    data[1U + pkt_len] = (uint8_t)rssi;
    data[2U + pkt_len] = (uint8_t)(rat_tick & 0xFFU);
    data[3U + pkt_len] = (uint8_t)((rat_tick >> 8U) & 0xFFU);
    data[4U + pkt_len] = (uint8_t)((rat_tick >> 16U) & 0xFFU);
    data[5U + pkt_len] = (uint8_t)((rat_tick >> 24U) & 0xFFU);
    data[6U + pkt_len] = rx_status_byte;
}

void RF_Params_init(RF_Params *params)
{
    assert(params != NULL);
    memset(params, 0, sizeof(*params));
    g_rf.params_init_calls++;
}

RF_Handle RF_open(RF_Object *pObj,
                  RF_Mode *pRfMode,
                  RF_RadioSetup *pRadioSetup,
                  RF_Params *params)
{
    assert(pObj != NULL);
    assert(pRfMode == &RF_prop);
    assert(pRadioSetup == (RF_RadioSetup *)&RF_cmdPropRadioDivSetup);
    assert(params != NULL);
    g_rf.open_calls++;
    if (g_rf.open_should_fail)
    {
        return NULL;
    }
    return (RF_Handle)pObj;
}

void RF_yield(RF_Handle h)
{
    g_rf.yield_calls++;
    g_rf.last_yield_handle = h;
}

static void mock_capture_rx_fields(void)
{
    g_rf.captured_rx_pnext_nonzero = (RF_cmdPropRx.pNextOp != NULL) ? 1U : 0U;
    g_rf.captured_rx_cond_rule = (uint8_t)RF_cmdPropRx.condition.rule;
    g_rf.captured_rx_fs_off = (uint8_t)RF_cmdPropRx.pktConf.bFsOff;
    g_rf.captured_rx_start_trig = (uint8_t)RF_cmdPropRx.startTrigger.triggerType;
    g_rf.captured_rx_start_past = (uint8_t)RF_cmdPropRx.startTrigger.pastTrig;
    g_rf.captured_rx_end_trig = (uint8_t)RF_cmdPropRx.endTrigger.triggerType;
    g_rf.captured_rx_end_time = RF_cmdPropRx.endTime;
    g_rf.captured_rx_poutput = RF_cmdPropRx.pOutput;

    if (g_rf.inject_rx_on_run)
    {
        mock_write_entry(g_q.head,
                         g_rf.inject_entry_status,
                         g_rf.inject_pkt_len,
                         g_rf.inject_payload,
                         g_rf.inject_rssi,
                         g_rf.inject_rat_tick,
                         g_rf.inject_status_byte);
    }
}

RF_EventMask RF_runCmd(RF_Handle h,
                       RF_Op *pOp,
                       RF_Priority ePri,
                       RF_Callback pCb,
                       RF_EventMask bmEvent)
{
    assert(h != NULL);
    assert(pOp != NULL);
    assert(ePri == RF_PriorityNormal);
    assert(pCb == NULL);
    assert(bmEvent == 0U);

    g_rf.run_cmd_calls++;
    g_rf.last_cmd_no = pOp->commandNo;
    g_rf.chain_tx_executed = 0U;
    g_rf.chain_rx_executed = 0U;

    if (pOp->commandNo == CMD_PROP_TX)
    {
        g_rf.captured_tx_pnext = RF_cmdPropTx.pNextOp;
        g_rf.captured_tx_pnext_nonzero = (RF_cmdPropTx.pNextOp != NULL) ? 1U : 0U;
        g_rf.captured_tx_cond_rule = (uint8_t)RF_cmdPropTx.condition.rule;
        g_rf.captured_tx_fs_off = (uint8_t)RF_cmdPropTx.pktConf.bFsOff;
        g_rf.captured_tx_start_trig = (uint8_t)RF_cmdPropTx.startTrigger.triggerType;
        g_rf.captured_tx_start_past = (uint8_t)RF_cmdPropTx.startTrigger.pastTrig;
        g_rf.chain_tx_executed = 1U;
        pOp->status = g_rf.next_cmd_status;

        if (RF_cmdPropTx.pNextOp != NULL &&
            RF_cmdPropTx.condition.rule == COND_STOP_ON_FALSE &&
            pOp->status == PROP_DONE_OK &&
            RF_cmdPropTx.pNextOp == (rfc_radioOp_t *)&RF_cmdPropRx)
        {
            g_rf.chain_rx_executed = 1U;
            mock_capture_rx_fields();
            RF_cmdPropRx.status = g_rf.next_rx_status;
        }
        return 0U;
    }
    else if (pOp->commandNo == CMD_PROP_RX)
    {
        mock_capture_rx_fields();
    }
    else if (pOp->commandNo == CMD_PROP_TX_ADV)
    {
        const rfc_CMD_PROP_TX_ADV_t *adv = (const rfc_CMD_PROP_TX_ADV_t *)pOp;

        g_rf.captured_tx_adv = *adv;
        if (adv->pPkt != NULL && adv->pktLen <= sizeof(g_rf.captured_tx_adv_bytes))
        {
            memcpy(g_rf.captured_tx_adv_bytes, adv->pPkt, adv->pktLen);
        }
    }
    else if (pOp->commandNo == CMD_PROP_RX_SNIFF)
    {
        uint32_t idx = g_rf.captured_sniff_count;
        uint16_t sniff_status = g_rf.next_cmd_status;
        uint32_t dt = g_rf.sniff_default_dt;

        g_rf.captured_sniff = RF_cmdPropRxSniff;
        if (idx < 64U)
        {
            g_rf.captured_sniff_starts[idx] = RF_cmdPropRxSniff.startTime;
        }
        g_rf.captured_sniff_count++;

        if (g_rf.sniff_script_idx < g_rf.sniff_script_len)
        {
            sniff_status = g_rf.sniff_statuses[g_rf.sniff_script_idx];
            dt = g_rf.sniff_dt_ticks[g_rf.sniff_script_idx];
            g_rf.sniff_script_idx++;
        }

        if (g_rf.inject_rx_on_run &&
            (sniff_status == PROP_DONE_OK ||
             (g_rf.sniff_inject_at >= 0 &&
              (int32_t)idx == g_rf.sniff_inject_at)))
        {
            mock_write_entry(g_q.head,
                             g_rf.inject_entry_status,
                             g_rf.inject_pkt_len,
                             g_rf.inject_payload,
                             g_rf.inject_rssi,
                             g_rf.inject_rat_tick,
                             g_rf.inject_status_byte);
        }

        if (dt > 0U)
        {
            if (TIME_DIFF(RF_cmdPropRxSniff.startTime, g_rf.mock_rat_time) > 0)
            {
                g_rf.mock_rat_time = RF_cmdPropRxSniff.startTime;
            }
            g_rf.mock_rat_time += dt;
        }
        pOp->status = sniff_status;
        return 0U;
    }

    pOp->status = g_rf.next_cmd_status;
    return 0U;
}

uint32_t RF_getCurrentTime(void)
{
    return g_rf.mock_rat_time;
}

uint8_t RFQueue_defineQueue(dataQueue_t *queue,
                            uint8_t *buf,
                            uint16_t buf_len,
                            uint8_t numEntries,
                            uint16_t length)
{
    assert(queue != NULL);
    assert(buf != NULL);
    g_q.define_calls++;
    g_q.last_num_entries = numEntries;
    g_q.last_entry_len = length;
    g_q.last_buf_len = buf_len;
    if (g_q.define_ret != 0U)
    {
        return g_q.define_ret;
    }
    queue->pCurrEntry = g_q.entries[0];
    queue->pLastEntry = g_q.entries[1];
    return 0U;
}

rfc_dataEntryGeneral_t *RFQueue_getDataEntry(void)
{
    g_q.get_entry_calls++;
    return (rfc_dataEntryGeneral_t *)(void *)g_q.entries[g_q.head];
}

uint8_t RFQueue_nextEntry(void)
{
    rfc_dataEntryGeneral_t *entry;

    g_q.next_entry_calls++;
    entry = (rfc_dataEntryGeneral_t *)(void *)g_q.entries[g_q.head];
    entry->status = DATA_ENTRY_PENDING;
    g_q.head = (uint8_t)((g_q.head + 1U) % g_q.entry_count);
    return 0U;
}

static void test_uninitialized_apis(void)
{
    uint8_t buf[16];
    int8_t rssi = 0;
    uint32_t ts = 0U;

    assert(!rf_link_is_initialized());
    rf_link_yield();
    assert(g_rf.yield_calls == 0U);
    assert(!rf_link_set_channel(0U));
    assert(!rf_link_send(buf, 4U));
    assert(rf_link_recv(buf, (uint8_t)sizeof(buf), 10U, &rssi) == -1);
    assert(rf_link_recv_ts(buf, (uint8_t)sizeof(buf), 10U, &rssi, &ts) == -1);
    assert(rf_link_tx_then_rx(buf, 4U, buf, (uint8_t)sizeof(buf), 10U, &rssi, &ts) == -1);
    assert(!rf_link_send_long_preamble(buf, 4U, RF_LINK_LONG_PREAMBLE_MS));
    assert(rf_link_rx_sniff(buf,
                            (uint8_t)sizeof(buf),
                            50U,
                            RF_LINK_SNIFF_RSSI_THR_DEFAULT,
                            &rssi,
                            &ts) == -1);
    assert(g_rf.run_cmd_calls == 0U);
}

static void test_init_and_idempotency(void)
{
    /* Queue setup failure */
    g_q.define_ret = 1U;
    assert(!rf_link_init());
    assert(!rf_link_is_initialized());
    assert(g_q.define_calls == 1U);
    assert(g_rf.open_calls == 0U);

    /* RF_open failure */
    g_q.define_ret = 0U;
    g_rf.open_should_fail = true;
    assert(!rf_link_init());
    assert(!rf_link_is_initialized());
    assert(g_q.define_calls == 2U);
    assert(g_rf.open_calls == 1U);

    /* Success */
    g_rf.open_should_fail = false;
    assert(rf_link_init());
    assert(rf_link_is_initialized());
    assert(g_q.last_num_entries == 2U);
    assert(g_q.last_entry_len == (RF_LINK_MAX_PAYLOAD + 7U));
    assert(g_q.last_buf_len >= 160U);
    assert(RF_cmdPropRx.pQueue != NULL);
    assert(RF_cmdPropRx.pOutput != NULL);
    assert(RF_cmdPropRx.rxConf.bAutoFlushIgnored == 1U);
    assert(RF_cmdPropRx.rxConf.bAutoFlushCrcErr == 1U);
    assert(RF_cmdPropRx.rxConf.bIncludeHdr == 1U);
    assert(RF_cmdPropRx.rxConf.bIncludeCrc == 0U);
    assert(RF_cmdPropRx.rxConf.bAppendRssi == 1U);
    assert(RF_cmdPropRx.rxConf.bAppendTimestamp == 1U);
    assert(RF_cmdPropRx.rxConf.bAppendStatus == 1U);
    assert(RF_cmdPropRx.pktConf.bRepeatOk == 0U);
    assert(RF_cmdPropRx.pktConf.bRepeatNok == 1U);
    assert(RF_cmdPropRx.maxPktLen == RF_LINK_MAX_PAYLOAD);

    /* Idempotent re-entry */
    assert(rf_link_init());
    assert(g_q.define_calls == 3U);
    assert(g_rf.open_calls == 2U);
}

static void test_rat_time_passthrough(void)
{
    g_rf.mock_rat_time = 0x00000000U;
    assert(rf_link_get_rat_time() == 0x00000000U);

    g_rf.mock_rat_time = 0x80000001U;
    assert(rf_link_get_rat_time() == 0x80000001U);

    g_rf.mock_rat_time = 0xFFFFFFF0U;
    assert(rf_link_get_rat_time() == 0xFFFFFFF0U);
}

static void test_set_channel_and_yield(void)
{
    static const uint16_t exp_freq[RF_LINK_CHANNEL_COUNT] = {
        433U, 433U, 434U, 434U
    };
    static const uint16_t exp_fract[RF_LINK_CHANNEL_COUNT] = {
        0x3333U, 0x999AU, 0x0000U, 0x6666U
    };
    uint8_t ch;
    uint32_t before_calls;

    for (ch = 0U; ch < RF_LINK_CHANNEL_COUNT; ch++)
    {
        g_rf.next_cmd_status = DONE_OK;
        assert(rf_link_set_channel(ch));
        assert(g_rf.last_cmd_no == CMD_FS);
        assert(RF_cmdFs.frequency == exp_freq[ch]);
        assert(RF_cmdFs.fractFreq == exp_fract[ch]);
    }

    g_rf.next_cmd_status = DONE_TIMEOUT;
    assert(!rf_link_set_channel(1U));

    before_calls = g_rf.run_cmd_calls;
    assert(!rf_link_set_channel(RF_LINK_CHANNEL_COUNT));
    assert(g_rf.run_cmd_calls == before_calls);

    rf_link_yield();
    assert(g_rf.yield_calls == 1U);
    assert(g_rf.last_yield_handle != NULL);
}

static void test_send(void)
{
    uint8_t payload[RF_LINK_MAX_PAYLOAD];
    uint32_t before_calls;
    uint8_t i;

    for (i = 0U; i < RF_LINK_MAX_PAYLOAD; i++)
    {
        payload[i] = (uint8_t)(0x5AU ^ i);
    }

    /* Pre-seed chaining/synth fields to confirm rf_link_send clears them. */
    RF_cmdPropTx.pNextOp = (rfc_radioOp_t *)&RF_cmdFs;
    RF_cmdPropTx.condition.rule = COND_ALWAYS;
    RF_cmdPropTx.pktConf.bFsOff = 1U;
    g_rf.next_cmd_status = PROP_DONE_OK;

    assert(rf_link_send(payload, 12U));
    assert(g_rf.last_cmd_no == CMD_PROP_TX);
    assert(RF_cmdPropTx.pktLen == 12U);
    assert(RF_cmdPropTx.pPkt == payload);
    assert(g_rf.captured_tx_pnext_nonzero == 0U);
    assert(g_rf.captured_tx_cond_rule == COND_NEVER);
    assert(g_rf.captured_tx_fs_off == 0U);

    /* Full 91 B AGG_DATA and 100 B RF_LINK_MAX_PAYLOAD send */
    assert(rf_link_send(payload, PROTO_AGG_MAX_LEN_50K));
    assert(RF_cmdPropTx.pktLen == PROTO_AGG_MAX_LEN_50K);
    assert(rf_link_send(payload, RF_LINK_MAX_PAYLOAD));
    assert(RF_cmdPropTx.pktLen == 100U);

    g_rf.next_cmd_status = PROP_ERROR_TXUNF;
    assert(!rf_link_send(payload, RF_LINK_MAX_PAYLOAD));

    before_calls = g_rf.run_cmd_calls;
    assert(!rf_link_send(NULL, 4U));
    assert(!rf_link_send(payload, 0U));
    assert(!rf_link_send(payload, (uint8_t)(RF_LINK_MAX_PAYLOAD + 1U)));
    assert(!rf_link_send(payload, 101U));
    assert(g_rf.run_cmd_calls == before_calls);
}

static void test_recv_ts_normal_and_boundaries(void)
{
    uint8_t rx_buf[RF_LINK_MAX_PAYLOAD + 4U];
    int8_t rssi;
    uint32_t ts;
    uint8_t i;
    int ret;
    uint32_t before_next;

    /* Normal receive with negative RSSI and 4B little-endian RAT timestamp */
    memset(rx_buf, 0xAA, sizeof(rx_buf));
    g_rf.inject_rx_on_run = true;
    g_rf.inject_entry_status = DATA_ENTRY_FINISHED;
    g_rf.inject_pkt_len = 10U;
    for (i = 0U; i < 10U; i++)
    {
        g_rf.inject_payload[i] = (uint8_t)(0x10U + i);
    }
    g_rf.inject_rssi = -87;
    g_rf.inject_rat_tick = 0xDEADBEEFU;
    g_rf.inject_status_byte = 0x00U;
    g_rf.next_cmd_status = PROP_DONE_OK;

    RF_cmdPropRx.pNextOp = (rfc_radioOp_t *)&RF_cmdFs;
    RF_cmdPropRx.condition.rule = COND_ALWAYS;
    RF_cmdPropRx.pktConf.bFsOff = 1U;
    RF_cmdPropRx.startTrigger.pastTrig = 1U;

    rssi = 0;
    ts = 0U;
    before_next = g_q.next_entry_calls;
    ret = rf_link_recv_ts(rx_buf,
                          (uint8_t)sizeof(rx_buf),
                          25U,
                          &rssi,
                          &ts);
    assert(ret == 10);
    assert(memcmp(rx_buf, g_rf.inject_payload, 10U) == 0);
    assert(rssi == -87);
    assert(ts == 0xDEADBEEFU);
    assert(g_rf.captured_rx_pnext_nonzero == 0U);
    assert(g_rf.captured_rx_cond_rule == COND_NEVER);
    assert(g_rf.captured_rx_fs_off == 0U);
    assert(g_rf.captured_rx_start_trig == TRIG_NOW);
    assert(g_rf.captured_rx_start_past == 0U);
    assert(g_rf.captured_rx_end_trig == TRIG_REL_START);
    assert(g_rf.captured_rx_end_time == 25U * RF_LINK_RAT_TICKS_PER_MS);
    assert(g_rf.captured_rx_poutput != NULL);
    assert(g_q.next_entry_calls == before_next + 1U);

    /* 91 B V3.0 50k AGG_DATA payload */
    for (i = 0U; i < PROTO_AGG_MAX_LEN_50K; i++)
    {
        g_rf.inject_payload[i] = (uint8_t)(0x20U + i);
    }
    g_rf.inject_pkt_len = PROTO_AGG_MAX_LEN_50K;
    g_rf.inject_rssi = -96;
    g_rf.inject_rat_tick = 0x87654321U;
    memset(rx_buf, 0xBB, sizeof(rx_buf));
    ret = rf_link_recv_ts(rx_buf, PROTO_AGG_MAX_LEN_50K, 50U, &rssi, &ts);
    assert(ret == (int)PROTO_AGG_MAX_LEN_50K);
    assert(memcmp(rx_buf, g_rf.inject_payload, PROTO_AGG_MAX_LEN_50K) == 0);
    assert(rssi == -96);
    assert(ts == 0x87654321U);
    assert(rx_buf[PROTO_AGG_MAX_LEN_50K] == 0xBB);

    /* Max length 100 B (RF_LINK_MAX_PAYLOAD) */
    for (i = 0U; i < RF_LINK_MAX_PAYLOAD; i++)
    {
        g_rf.inject_payload[i] = (uint8_t)(0xA0U + (i & 0x3FU));
    }
    g_rf.inject_pkt_len = RF_LINK_MAX_PAYLOAD;
    g_rf.inject_rssi = -112;
    g_rf.inject_rat_tick = 0x12345678U;
    memset(rx_buf, 0xCC, sizeof(rx_buf));
    ret = rf_link_recv_ts(rx_buf, RF_LINK_MAX_PAYLOAD, 500000U, &rssi, &ts);
    assert(ret == (int)RF_LINK_MAX_PAYLOAD);
    assert(memcmp(rx_buf, g_rf.inject_payload, RF_LINK_MAX_PAYLOAD) == 0);
    assert(rssi == -112);
    assert(ts == 0x12345678U);
    assert(g_rf.captured_rx_end_time == 500000U * RF_LINK_RAT_TICKS_PER_MS);
    assert(rx_buf[RF_LINK_MAX_PAYLOAD] == 0xCC);

    /* 0 B payload */
    g_rf.inject_pkt_len = 0U;
    g_rf.inject_rssi = -55;
    g_rf.inject_rat_tick = 0x00010203U;
    ret = rf_link_recv_ts(rx_buf, 1U, 5U, &rssi, &ts);
    assert(ret == 0);
    assert(rssi == -55);
    assert(ts == 0x00010203U);

    /* NULL optional outputs */
    g_rf.inject_pkt_len = 4U;
    ret = rf_link_recv_ts(rx_buf, 8U, 5U, NULL, NULL);
    assert(ret == 4);

    /* Oversized pkt_len > max_len: reject without overwrite, free entry */
    memset(rx_buf, 0xEE, sizeof(rx_buf));
    g_rf.inject_pkt_len = 8U;
    before_next = g_q.next_entry_calls;
    ret = rf_link_recv_ts(rx_buf, 7U, 5U, &rssi, &ts);
    assert(ret == -1);
    assert(g_q.next_entry_calls == before_next + 1U);
    assert(rx_buf[0] == 0xEE);

    /* Oversized pkt_len > RF_LINK_MAX_PAYLOAD: reject and free entry */
    g_rf.inject_pkt_len = (uint8_t)(RF_LINK_MAX_PAYLOAD + 1U);
    before_next = g_q.next_entry_calls;
    ret = rf_link_recv_ts(rx_buf,
                          (uint8_t)(RF_LINK_MAX_PAYLOAD + 4U),
                          5U,
                          &rssi,
                          &ts);
    assert(ret == -1);
    assert(g_q.next_entry_calls == before_next + 1U);
    assert(rx_buf[0] == 0xEE);

    /* Compatibility wrapper rf_link_recv() */
    g_rf.inject_pkt_len = 6U;
    g_rf.inject_rssi = -73;
    rssi = 0;
    ret = rf_link_recv(rx_buf, 16U, 10U, &rssi);
    assert(ret == 6);
    assert(rssi == -73);
}

static void test_recv_ts_statuses_and_drain(void)
{
    uint8_t rx_buf[RF_LINK_MAX_PAYLOAD];
    int8_t rssi = 0;
    uint32_t ts = 0U;
    uint32_t before_calls;
    uint32_t before_next;
    int ret;

    /* Invalid parameters */
    before_calls = g_rf.run_cmd_calls;
    assert(rf_link_recv_ts(NULL, 8U, 10U, &rssi, &ts) == -1);
    assert(rf_link_recv_ts(rx_buf, 0U, 10U, &rssi, &ts) == -1);
    assert(rf_link_recv_ts(rx_buf, 8U, 0U, &rssi, &ts) == -1);
    assert(rf_link_recv_ts(rx_buf, 8U, 500001U, &rssi, &ts) == -1);
    assert(g_rf.run_cmd_calls == before_calls);

    /* PROP_DONE_RXTIMEOUT -> 0 */
    g_rf.inject_rx_on_run = false;
    g_rf.next_cmd_status = PROP_DONE_RXTIMEOUT;
    assert(rf_link_recv_ts(rx_buf, sizeof(rx_buf), 10U, &rssi, &ts) == 0);

    /* PROP_DONE_ENDED with DATA_ENTRY_FINISHED -> extract frame + timestamp */
    g_rf.inject_rx_on_run = true;
    g_rf.inject_entry_status = DATA_ENTRY_FINISHED;
    g_rf.inject_pkt_len = 5U;
    g_rf.inject_payload[0] = 0x31U;
    g_rf.inject_payload[1] = 0x32U;
    g_rf.inject_payload[2] = 0x33U;
    g_rf.inject_payload[3] = 0x34U;
    g_rf.inject_payload[4] = 0x35U;
    g_rf.inject_rssi = -91;
    g_rf.inject_rat_tick = 0xCAFEBABEU;
    g_rf.next_cmd_status = PROP_DONE_ENDED;
    ret = rf_link_recv_ts(rx_buf, sizeof(rx_buf), 10U, &rssi, &ts);
    assert(ret == 5);
    assert(memcmp(rx_buf, "12345", 5U) == 0);
    assert(rssi == -91);
    assert(ts == 0xCAFEBABEU);

    /* PROP_DONE_ENDED with DATA_ENTRY_PENDING -> 0 */
    g_rf.inject_rx_on_run = false;
    mock_write_entry(g_q.head, DATA_ENTRY_PENDING, 0U, NULL, 0, 0U, 0U);
    g_rf.next_cmd_status = PROP_DONE_ENDED;
    assert(rf_link_recv_ts(rx_buf, sizeof(rx_buf), 10U, &rssi, &ts) == 0);

    /* PROP_ERROR_RXOVF -> -1 and drains finished entry */
    g_rf.inject_rx_on_run = true;
    g_rf.inject_entry_status = DATA_ENTRY_FINISHED;
    g_rf.inject_pkt_len = 3U;
    g_rf.next_cmd_status = PROP_ERROR_RXOVF;
    before_next = g_q.next_entry_calls;
    assert(rf_link_recv_ts(rx_buf, sizeof(rx_buf), 10U, &rssi, &ts) == -1);
    assert(g_q.next_entry_calls == before_next + 1U);

    /* Pre-existing dirty FINISHED + UNFINISHED entries drained before RX */
    g_rf.inject_rx_on_run = false;
    g_rf.next_cmd_status = PROP_DONE_RXTIMEOUT;
    mock_write_entry(g_q.head, DATA_ENTRY_FINISHED, 2U, NULL, 0, 0U, 0U);
    mock_write_entry((uint8_t)((g_q.head + 1U) % MOCK_QUEUE_CAPACITY),
                     DATA_ENTRY_UNFINISHED,
                     2U,
                     NULL,
                     0,
                     0U,
                     0U);
    before_next = g_q.next_entry_calls;
    assert(rf_link_recv_ts(rx_buf, sizeof(rx_buf), 10U, &rssi, &ts) == 0);
    assert(g_q.next_entry_calls == before_next + 2U);
}

static void test_tx_then_rx(void)
{
    uint8_t tx_buf[RF_LINK_MAX_PAYLOAD];
    uint8_t rx_buf[RF_LINK_MAX_PAYLOAD + 4U];
    int8_t rssi = 0;
    uint32_t ts = 0U;
    uint32_t before_calls;
    uint32_t before_next;
    int ret;

    memset(tx_buf, 0x3CU, sizeof(tx_buf));
    memset(rx_buf, 0xAA, sizeof(rx_buf));

    /* Invalid parameter boundaries must reject without calling RF_runCmd. */
    before_calls = g_rf.run_cmd_calls;
    assert(rf_link_tx_then_rx(NULL, 4U, rx_buf, 16U, 20U, &rssi, &ts) == -1);
    assert(rf_link_tx_then_rx(tx_buf, 0U, rx_buf, 16U, 20U, &rssi, &ts) == -1);
    assert(rf_link_tx_then_rx(tx_buf,
                              (uint8_t)(RF_LINK_MAX_PAYLOAD + 1U),
                              rx_buf,
                              16U,
                              20U,
                              &rssi,
                              &ts) == -1);
    assert(rf_link_tx_then_rx(tx_buf, 4U, NULL, 16U, 20U, &rssi, &ts) == -1);
    assert(rf_link_tx_then_rx(tx_buf, 4U, rx_buf, 0U, 20U, &rssi, &ts) == -1);
    assert(rf_link_tx_then_rx(tx_buf, 4U, rx_buf, 16U, 0U, &rssi, &ts) == -1);
    assert(rf_link_tx_then_rx(tx_buf, 4U, rx_buf, 16U, 500001U, &rssi, &ts) == -1);
    assert(g_rf.run_cmd_calls == before_calls);

    /* Normal chained TX -> RX without FS relock */
    g_rf.inject_rx_on_run = true;
    g_rf.inject_entry_status = DATA_ENTRY_FINISHED;
    g_rf.inject_pkt_len = 7U;
    memcpy(g_rf.inject_payload, "ACKDATA", 7U);
    g_rf.inject_rssi = -79;
    g_rf.inject_rat_tick = 0x55AA1234U;
    g_rf.next_cmd_status = PROP_DONE_OK;
    g_rf.next_rx_status = PROP_DONE_OK;

    before_next = g_q.next_entry_calls;
    ret = rf_link_tx_then_rx(tx_buf,
                             12U,
                             rx_buf,
                             (uint8_t)sizeof(rx_buf),
                             30U,
                             &rssi,
                             &ts);
    assert(ret == 7);
    assert(memcmp(rx_buf, "ACKDATA", 7U) == 0);
    assert(rssi == -79);
    assert(ts == 0x55AA1234U);
    assert(g_rf.last_cmd_no == CMD_PROP_TX);
    assert(g_rf.chain_tx_executed == 1U);
    assert(g_rf.chain_rx_executed == 1U);
    assert(g_rf.captured_tx_pnext == (rfc_radioOp_t *)&RF_cmdPropRx);
    assert(g_rf.captured_tx_cond_rule == COND_STOP_ON_FALSE);
    assert(g_rf.captured_tx_fs_off == 0U);
    assert(g_rf.captured_tx_start_trig == TRIG_NOW);
    assert(g_rf.captured_tx_start_past == 0U);
    assert(g_rf.captured_rx_pnext_nonzero == 0U);
    assert(g_rf.captured_rx_cond_rule == COND_NEVER);
    assert(g_rf.captured_rx_fs_off == 0U);
    assert(g_rf.captured_rx_start_trig == TRIG_NOW);
    assert(g_rf.captured_rx_start_past == 0U);
    assert(g_rf.captured_rx_end_trig == TRIG_REL_PREVEND);
    assert(g_rf.captured_rx_end_time == 30U * RF_LINK_RAT_TICKS_PER_MS);
    assert(g_rf.captured_rx_poutput != NULL);
    assert(g_q.next_entry_calls == before_next + 1U);

    /* Chaining fields must be reset immediately on return */
    assert(RF_cmdPropTx.pNextOp == NULL);
    assert(RF_cmdPropTx.condition.rule == COND_NEVER);
    assert(RF_cmdPropRx.endTrigger.triggerType == TRIG_REL_START);

    /* Follow-up standalone TX remains unchained */
    g_rf.next_cmd_status = PROP_DONE_OK;
    assert(rf_link_send(tx_buf, 8U));
    assert(g_rf.chain_tx_executed == 1U);
    assert(g_rf.chain_rx_executed == 0U);
    assert(g_rf.captured_tx_pnext == NULL);
    assert(g_rf.captured_tx_cond_rule == COND_NEVER);

    /* TX OK + 91 B and 100 B chained TX -> RX */
    g_rf.inject_rx_on_run = true;
    g_rf.inject_entry_status = DATA_ENTRY_FINISHED;
    g_rf.inject_pkt_len = PROTO_AGG_MAX_LEN_50K;
    memset(g_rf.inject_payload, 0x91, PROTO_AGG_MAX_LEN_50K);
    g_rf.inject_rssi = -88;
    g_rf.inject_rat_tick = 0x11223344U;
    g_rf.next_cmd_status = PROP_DONE_OK;
    g_rf.next_rx_status = PROP_DONE_OK;
    memset(rx_buf, 0xAA, sizeof(rx_buf));
    ret = rf_link_tx_then_rx(tx_buf,
                             PROTO_AGG_MAX_LEN_50K,
                             rx_buf,
                             (uint8_t)sizeof(rx_buf),
                             30U,
                             &rssi,
                             &ts);
    assert(ret == (int)PROTO_AGG_MAX_LEN_50K);
    assert(RF_cmdPropTx.pktLen == PROTO_AGG_MAX_LEN_50K);
    assert(memcmp(rx_buf, g_rf.inject_payload, PROTO_AGG_MAX_LEN_50K) == 0);
    assert(rssi == -88);
    assert(ts == 0x11223344U);

    g_rf.inject_pkt_len = RF_LINK_MAX_PAYLOAD;
    memset(g_rf.inject_payload, 0x64, RF_LINK_MAX_PAYLOAD);
    memset(rx_buf, 0xCC, sizeof(rx_buf));
    ret = rf_link_tx_then_rx(tx_buf,
                             RF_LINK_MAX_PAYLOAD,
                             rx_buf,
                             RF_LINK_MAX_PAYLOAD,
                             30U,
                             &rssi,
                             &ts);
    assert(ret == 100);
    assert(RF_cmdPropTx.pktLen == 100U);
    assert(memcmp(rx_buf, g_rf.inject_payload, 100U) == 0);
    assert(rx_buf[100] == 0xCC);

    /* TX OK + RX timeout -> 0 */
    g_rf.inject_rx_on_run = false;
    g_rf.next_cmd_status = PROP_DONE_OK;
    g_rf.next_rx_status = PROP_DONE_RXTIMEOUT;
    assert(rf_link_tx_then_rx(tx_buf, 6U, rx_buf, 16U, 15U, &rssi, &ts) == 0);
    assert(g_rf.chain_rx_executed == 1U);

    /* TX OK + PROP_DONE_ENDED with FINISHED packet -> len + timestamp */
    g_rf.inject_rx_on_run = true;
    g_rf.inject_entry_status = DATA_ENTRY_FINISHED;
    g_rf.inject_pkt_len = 4U;
    memcpy(g_rf.inject_payload, "END!", 4U);
    g_rf.inject_rssi = -64;
    g_rf.inject_rat_tick = 0x0F1E2D3CU;
    g_rf.next_rx_status = PROP_DONE_ENDED;
    ret = rf_link_tx_then_rx(tx_buf, 6U, rx_buf, 16U, 15U, &rssi, &ts);
    assert(ret == 4);
    assert(memcmp(rx_buf, "END!", 4U) == 0);
    assert(rssi == -64);
    assert(ts == 0x0F1E2D3CU);

    /* TX OK + PROP_DONE_ENDED with PENDING entry -> 0 */
    g_rf.inject_rx_on_run = false;
    mock_write_entry(g_q.head, DATA_ENTRY_PENDING, 0U, NULL, 0, 0U, 0U);
    g_rf.next_rx_status = PROP_DONE_ENDED;
    assert(rf_link_tx_then_rx(tx_buf, 6U, rx_buf, 16U, 15U, &rssi, &ts) == 0);

    /* TX failure -> -1, RX skipped, chaining fields reset */
    g_rf.next_cmd_status = PROP_ERROR_TXUNF;
    g_rf.next_rx_status = PROP_DONE_OK;
    assert(rf_link_tx_then_rx(tx_buf, 6U, rx_buf, 16U, 15U, &rssi, &ts) == -1);
    assert(g_rf.chain_tx_executed == 1U);
    assert(g_rf.chain_rx_executed == 0U);
    assert(RF_cmdPropTx.pNextOp == NULL);
    assert(RF_cmdPropTx.condition.rule == COND_NEVER);
    assert(RF_cmdPropRx.endTrigger.triggerType == TRIG_REL_START);

    /* TX OK + RX buffer too small -> -1, no overwrite, entry freed */
    memset(rx_buf, 0xDD, sizeof(rx_buf));
    g_rf.inject_rx_on_run = true;
    g_rf.inject_entry_status = DATA_ENTRY_FINISHED;
    g_rf.inject_pkt_len = 8U;
    g_rf.next_cmd_status = PROP_DONE_OK;
    g_rf.next_rx_status = PROP_DONE_OK;
    before_next = g_q.next_entry_calls;
    assert(rf_link_tx_then_rx(tx_buf, 6U, rx_buf, 7U, 15U, &rssi, &ts) == -1);
    assert(g_q.next_entry_calls == before_next + 1U);
    assert(rx_buf[0] == 0xDD);

    /* Dirty FINISHED + UNFINISHED entries drained prior to chained TX -> RX */
    g_rf.inject_rx_on_run = false;
    g_rf.next_rx_status = PROP_DONE_RXTIMEOUT;
    mock_write_entry(g_q.head, DATA_ENTRY_FINISHED, 2U, NULL, 0, 0U, 0U);
    mock_write_entry((uint8_t)((g_q.head + 1U) % MOCK_QUEUE_CAPACITY),
                     DATA_ENTRY_UNFINISHED,
                     2U,
                     NULL,
                     0,
                     0U,
                     0U);
    before_next = g_q.next_entry_calls;
    assert(rf_link_tx_then_rx(tx_buf, 6U, rx_buf, 16U, 15U, &rssi, &ts) == 0);
    assert(g_q.next_entry_calls == before_next + 2U);
}

static void mock_reset_sniff_script(void)
{
    g_rf.sniff_script_len = 0U;
    g_rf.sniff_script_idx = 0U;
    g_rf.sniff_default_dt = 0U;
    g_rf.sniff_inject_at = -1;
    g_rf.captured_sniff_count = 0U;
    memset(g_rf.sniff_statuses, 0, sizeof(g_rf.sniff_statuses));
    memset(g_rf.sniff_dt_ticks, 0, sizeof(g_rf.sniff_dt_ticks));
    memset(g_rf.captured_sniff_starts, 0, sizeof(g_rf.captured_sniff_starts));
}

static void test_send_long_preamble(void)
{
    uint8_t bcn[11];
    uint8_t full[RF_LINK_MAX_PAYLOAD];
    uint8_t i;
    uint32_t before_calls;

    for (i = 0U; i < 11U; i++)
    {
        bcn[i] = (uint8_t)(0xB0U + i);
    }
    for (i = 0U; i < RF_LINK_MAX_PAYLOAD; i++)
    {
        full[i] = (uint8_t)(0x40U + i);
    }

    /* Invalid parameters rejected without calling RF_runCmd */
    before_calls = g_rf.run_cmd_calls;
    assert(!rf_link_send_long_preamble(NULL, 11U, 8U));
    assert(!rf_link_send_long_preamble(bcn, 0U, 8U));
    assert(!rf_link_send_long_preamble(bcn,
                                       (uint8_t)(RF_LINK_MAX_PAYLOAD + 1U),
                                       8U));
    assert(!rf_link_send_long_preamble(bcn, 11U, 0U));
    assert(!rf_link_send_long_preamble(bcn,
                                       11U,
                                       (uint16_t)(RF_LINK_MAX_PREAMBLE_MS + 1U)));
    assert(g_rf.run_cmd_calls == before_calls);

    /* Normal 8 ms AREA_BCN (11 B payload) */
    g_rf.next_cmd_status = PROP_DONE_OK;
    assert(rf_link_send_long_preamble(bcn, 11U, RF_LINK_LONG_PREAMBLE_MS));
    assert(g_rf.last_cmd_no == CMD_PROP_TX_ADV);
    assert(g_rf.captured_tx_adv.commandNo == CMD_PROP_TX_ADV);
    assert(g_rf.captured_tx_adv.pNextOp == NULL);
    assert(g_rf.captured_tx_adv.condition.rule == COND_NEVER);
    assert(g_rf.captured_tx_adv.startTrigger.triggerType == TRIG_NOW);
    assert(g_rf.captured_tx_adv.pktConf.bFsOff == 0U);
    assert(g_rf.captured_tx_adv.pktConf.bUseCrc == 1U);
    assert(g_rf.captured_tx_adv.numHdrBits == 0U);
    assert(g_rf.captured_tx_adv.pktLen == 12U);
    assert(g_rf.captured_tx_adv.preTrigger.triggerType == TRIG_REL_START);
    assert(g_rf.captured_tx_adv.preTime ==
           (8U * RF_LINK_RAT_TICKS_PER_MS) + 1600U);
    assert(g_rf.captured_tx_adv.syncWord == 0x930B51DEU);
    assert(g_rf.captured_tx_adv_bytes[0] == 11U);
    assert(memcmp(&g_rf.captured_tx_adv_bytes[1], bcn, 11U) == 0);

    /* 91 B payload and max 100 B payload at RF_LINK_MAX_PREAMBLE_MS */
    assert(rf_link_send_long_preamble(full,
                                      PROTO_AGG_MAX_LEN_50K,
                                      RF_LINK_LONG_PREAMBLE_MS));
    assert(g_rf.captured_tx_adv.pktLen == (PROTO_AGG_MAX_LEN_50K + 1U));
    assert(g_rf.captured_tx_adv_bytes[0] == PROTO_AGG_MAX_LEN_50K);
    assert(memcmp(&g_rf.captured_tx_adv_bytes[1],
                  full,
                  PROTO_AGG_MAX_LEN_50K) == 0);

    assert(rf_link_send_long_preamble(full,
                                      RF_LINK_MAX_PAYLOAD,
                                      RF_LINK_MAX_PREAMBLE_MS));
    assert(g_rf.captured_tx_adv.pktLen == (RF_LINK_MAX_PAYLOAD + 1U));
    assert(g_rf.captured_tx_adv.preTime ==
           ((uint32_t)RF_LINK_MAX_PREAMBLE_MS * RF_LINK_RAT_TICKS_PER_MS) +
           1600U);
    assert(g_rf.captured_tx_adv_bytes[0] == RF_LINK_MAX_PAYLOAD);
    assert(memcmp(&g_rf.captured_tx_adv_bytes[1],
                  full,
                  RF_LINK_MAX_PAYLOAD) == 0);

    /* TX error returns false */
    g_rf.next_cmd_status = PROP_ERROR_TXUNF;
    assert(!rf_link_send_long_preamble(bcn, 11U, 8U));
}

static void test_rx_sniff(void)
{
    uint8_t rx_buf[RF_LINK_MAX_PAYLOAD + 4U];
    int8_t rssi = 0;
    uint32_t ts = 0U;
    uint32_t before_calls;
    uint32_t before_next;
    rf_link_sniff_stats_t stats;
    int ret;

    /* NULL pointer safety for stats getter */
    rf_link_get_last_sniff_stats(NULL);

    /* Invalid parameter boundaries rejected without calling RF_runCmd */
    before_calls = g_rf.run_cmd_calls;
    assert(rf_link_rx_sniff(NULL,
                            16U,
                            50U,
                            RF_LINK_SNIFF_RSSI_THR_DEFAULT,
                            &rssi,
                            &ts) == -1);
    assert(rf_link_rx_sniff(rx_buf,
                            0U,
                            50U,
                            RF_LINK_SNIFF_RSSI_THR_DEFAULT,
                            &rssi,
                            &ts) == -1);
    assert(rf_link_rx_sniff(rx_buf,
                            16U,
                            0U,
                            RF_LINK_SNIFF_RSSI_THR_DEFAULT,
                            &rssi,
                            &ts) == -1);
    assert(rf_link_rx_sniff(rx_buf,
                            16U,
                            500001U,
                            RF_LINK_SNIFF_RSSI_THR_DEFAULT,
                            &rssi,
                            &ts) == -1);
    assert(g_rf.run_cmd_calls == before_calls);

    /* Multi-round IDLE/IDLETIMEOUT/RXTIMEOUT + fake-busy catch-up -> OK */
    mock_reset_sniff_script();
    g_rf.mock_rat_time = 100000U;
    g_rf.sniff_script_len = 5U;
    g_rf.sniff_statuses[0] = PROP_DONE_IDLE;
    g_rf.sniff_dt_ticks[0] = 3000U;
    g_rf.sniff_statuses[1] = PROP_DONE_IDLETIMEOUT;
    g_rf.sniff_dt_ticks[1] = 3000U;
    g_rf.sniff_statuses[2] = PROP_DONE_RXTIMEOUT;
    g_rf.sniff_dt_ticks[2] = 42000U;
    g_rf.sniff_statuses[3] = PROP_DONE_ENDED;
    g_rf.sniff_dt_ticks[3] = 3000U;
    g_rf.sniff_statuses[4] = PROP_DONE_OK;
    g_rf.sniff_dt_ticks[4] = 8000U;

    g_rf.inject_rx_on_run = true;
    g_rf.inject_entry_status = DATA_ENTRY_FINISHED;
    g_rf.inject_pkt_len = 11U;
    memcpy(g_rf.inject_payload, "AREA_BCN_V3", 11U);
    g_rf.inject_rssi = -102;
    g_rf.inject_rat_tick = 0x13572468U;

    ret = rf_link_rx_sniff(rx_buf,
                           (uint8_t)sizeof(rx_buf),
                           100U,
                           RF_LINK_SNIFF_RSSI_THR_DEFAULT,
                           &rssi,
                           &ts);
    assert(ret == 11);
    assert(memcmp(rx_buf, "AREA_BCN_V3", 11U) == 0);
    assert(rssi == -102);
    assert(ts == 0x13572468U);
    assert(g_rf.captured_sniff_count == 5U);
    assert(g_rf.captured_sniff_starts[0] == 100000U);
    assert(g_rf.captured_sniff_starts[1] == 120000U);
    assert(g_rf.captured_sniff_starts[2] == 140000U);
    assert(g_rf.captured_sniff_starts[3] == 182000U);
    assert(g_rf.captured_sniff_starts[4] == 202000U);

    memset(&stats, 0xFF, sizeof(stats));
    rf_link_get_last_sniff_stats(&stats);
    assert(stats.total_steps == 5U);
    assert(stats.done_ok == 1U);
    assert(stats.done_idle == 1U);
    assert(stats.done_idle_timeout == 1U);
    assert(stats.done_rx_timeout == 1U);
    assert(stats.done_ended_empty == 1U);
    assert(stats.done_err == 0U);
    assert(stats.last_status == PROP_DONE_OK);

    /* Invalid-parameter call must not corrupt previous valid stats */
    assert(rf_link_rx_sniff(NULL,
                            16U,
                            50U,
                            RF_LINK_SNIFF_RSSI_THR_DEFAULT,
                            &rssi,
                            &ts) == -1);
    memset(&stats, 0xFF, sizeof(stats));
    rf_link_get_last_sniff_stats(&stats);
    assert(stats.total_steps == 5U);
    assert(stats.done_ok == 1U);
    assert(stats.done_idle == 1U);
    assert(stats.done_idle_timeout == 1U);
    assert(stats.done_rx_timeout == 1U);
    assert(stats.done_ended_empty == 1U);
    assert(stats.done_err == 0U);
    assert(stats.last_status == PROP_DONE_OK);

    /* Exact register config checks */
    assert(g_rf.captured_sniff.commandNo == CMD_PROP_RX_SNIFF);
    assert(g_rf.captured_sniff.pNextOp == NULL);
    assert(g_rf.captured_sniff.condition.rule == COND_NEVER);
    assert(g_rf.captured_sniff.pktConf.bFsOff == 0U);
    assert(g_rf.captured_sniff.pktConf.bRepeatOk == 0U);
    assert(g_rf.captured_sniff.pktConf.bRepeatNok == 1U);
    assert(g_rf.captured_sniff.rxConf.bAppendTimestamp == 1U);
    assert(g_rf.captured_sniff.syncWord == 0x930B51DEU);
    assert(g_rf.captured_sniff.pQueue != NULL);
    assert(g_rf.captured_sniff.pOutput != NULL);
    assert(g_rf.captured_sniff.maxPktLen == RF_LINK_MAX_PAYLOAD);
    assert(g_rf.captured_sniff.csConf.bEnaRssi == 1U);
    assert(g_rf.captured_sniff.csConf.bEnaCorr == 1U);
    assert(g_rf.captured_sniff.csConf.operation == 1U);
    assert(g_rf.captured_sniff.csConf.busyOp == 1U);
    assert(g_rf.captured_sniff.csConf.idleOp == 1U);
    assert(g_rf.captured_sniff.csConf.timeoutRes == 1U);
    assert(g_rf.captured_sniff.rssiThr == RF_LINK_SNIFF_RSSI_THR_DEFAULT);
    assert(g_rf.captured_sniff.numRssiIdle == 2U);
    assert(g_rf.captured_sniff.numRssiBusy == 1U);
    assert(g_rf.captured_sniff.corrPeriod == 3840U);
    assert(g_rf.captured_sniff.corrConfig.numCorrInv == 1U);
    assert(g_rf.captured_sniff.corrConfig.numCorrBusy == 1U);
    assert(g_rf.captured_sniff.csEndTrigger.triggerType == TRIG_REL_START);
    assert(g_rf.captured_sniff.csEndTrigger.pastTrig == 0U);
    assert(g_rf.captured_sniff.csEndTime == 3600U);
    assert(g_rf.captured_sniff.endTrigger.triggerType == TRIG_REL_START);
    assert(g_rf.captured_sniff.endTrigger.pastTrig == 0U);
    assert(g_rf.captured_sniff.endTime == 42000U);
    assert(g_rf.captured_sniff.startTrigger.triggerType == TRIG_ABSTIME);
    assert(g_rf.captured_sniff.startTrigger.pastTrig == 1U);

    /* Custom rssiThr (-111 dBm) and PROP_DONE_ENDED with FINISHED packet */
    mock_reset_sniff_script();
    g_rf.mock_rat_time = 50000U;
    g_rf.sniff_script_len = 1U;
    g_rf.sniff_statuses[0] = PROP_DONE_ENDED;
    g_rf.sniff_dt_ticks[0] = 9000U;
    g_rf.sniff_inject_at = 0;
    g_rf.inject_rx_on_run = true;
    g_rf.inject_entry_status = DATA_ENTRY_FINISHED;
    g_rf.inject_pkt_len = 4U;
    memcpy(g_rf.inject_payload, "SNIF", 4U);
    g_rf.inject_rssi = -111;
    g_rf.inject_rat_tick = 0xAABBCCDD;
    ret = rf_link_rx_sniff(rx_buf, 16U, 50U, -111, &rssi, &ts);
    assert(ret == 4);
    assert(memcmp(rx_buf, "SNIF", 4U) == 0);
    assert(rssi == -111);
    assert(ts == 0xAABBCCDD);
    assert(g_rf.captured_sniff.rssiThr == -111);

    /* Valid call resets all counters; ENDED with packet counts as done_ok */
    memset(&stats, 0xFF, sizeof(stats));
    rf_link_get_last_sniff_stats(&stats);
    assert(stats.total_steps == 1U);
    assert(stats.done_ok == 1U);
    assert(stats.done_idle == 0U);
    assert(stats.done_idle_timeout == 0U);
    assert(stats.done_rx_timeout == 0U);
    assert(stats.done_ended_empty == 0U);
    assert(stats.done_err == 0U);
    assert(stats.last_status == PROP_DONE_ENDED);

    /* 32-bit RAT wraparound timeout across 0xFFFFFFFF -> 0 */
    mock_reset_sniff_script();
    g_rf.inject_rx_on_run = false;
    g_rf.mock_rat_time = 0xFFFE0000U;
    g_rf.next_cmd_status = PROP_DONE_IDLE;
    g_rf.sniff_default_dt = 20000U;
    ret = rf_link_rx_sniff(rx_buf,
                           16U,
                           265U,
                           RF_LINK_SNIFF_RSSI_THR_DEFAULT,
                           &rssi,
                           &ts);
    assert(ret == 0);
    assert(g_rf.captured_sniff_count == 53U);

    /* Frozen clock (dt = 0) terminates in finite steps via next_start */
    mock_reset_sniff_script();
    g_rf.mock_rat_time = 1000U;
    g_rf.next_cmd_status = PROP_DONE_IDLE;
    g_rf.sniff_default_dt = 0U;
    ret = rf_link_rx_sniff(rx_buf,
                           16U,
                           21U,
                           RF_LINK_SNIFF_RSSI_THR_DEFAULT,
                           &rssi,
                           &ts);
    assert(ret == 0);
    assert(g_rf.captured_sniff_count == 5U);

    /* Hardware error drains finished entry and returns -1 */
    mock_reset_sniff_script();
    g_rf.inject_rx_on_run = true;
    g_rf.inject_entry_status = DATA_ENTRY_FINISHED;
    g_rf.inject_pkt_len = 2U;
    g_rf.sniff_inject_at = 0;
    g_rf.next_cmd_status = PROP_ERROR_RXOVF;
    before_next = g_q.next_entry_calls;
    ret = rf_link_rx_sniff(rx_buf,
                           16U,
                           50U,
                           RF_LINK_SNIFF_RSSI_THR_DEFAULT,
                           &rssi,
                           &ts);
    assert(ret == -1);
    assert(g_q.next_entry_calls == before_next + 1U);
    memset(&stats, 0xFF, sizeof(stats));
    rf_link_get_last_sniff_stats(&stats);
    assert(stats.total_steps == 1U);
    assert(stats.done_ok == 0U);
    assert(stats.done_idle == 0U);
    assert(stats.done_idle_timeout == 0U);
    assert(stats.done_rx_timeout == 0U);
    assert(stats.done_ended_empty == 0U);
    assert(stats.done_err == 1U);
    assert(stats.last_status == PROP_ERROR_RXOVF);

    /* Hit frame larger than max_len returns -1 and frees entry */
    mock_reset_sniff_script();
    memset(rx_buf, 0xCC, sizeof(rx_buf));
    g_rf.inject_rx_on_run = true;
    g_rf.inject_entry_status = DATA_ENTRY_FINISHED;
    g_rf.inject_pkt_len = 10U;
    g_rf.next_cmd_status = PROP_DONE_OK;
    before_next = g_q.next_entry_calls;
    ret = rf_link_rx_sniff(rx_buf,
                           9U,
                           50U,
                           RF_LINK_SNIFF_RSSI_THR_DEFAULT,
                           &rssi,
                           &ts);
    assert(ret == -1);
    assert(g_q.next_entry_calls == before_next + 1U);
    assert(rx_buf[0] == 0xCC);
    memset(&stats, 0xFF, sizeof(stats));
    rf_link_get_last_sniff_stats(&stats);
    assert(stats.total_steps == 1U);
    assert(stats.done_ok == 0U);
    assert(stats.done_idle == 0U);
    assert(stats.done_idle_timeout == 0U);
    assert(stats.done_rx_timeout == 0U);
    assert(stats.done_ended_empty == 0U);
    assert(stats.done_err == 1U);
    assert(stats.last_status == PROP_DONE_OK);

    /* PROP_DONE_ENDED with oversized frame returns -1, counts done_err */
    mock_reset_sniff_script();
    memset(rx_buf, 0xDD, sizeof(rx_buf));
    g_rf.inject_rx_on_run = true;
    g_rf.inject_entry_status = DATA_ENTRY_FINISHED;
    g_rf.inject_pkt_len = 10U;
    g_rf.sniff_inject_at = 0;
    g_rf.next_cmd_status = PROP_DONE_ENDED;
    before_next = g_q.next_entry_calls;
    ret = rf_link_rx_sniff(rx_buf,
                           9U,
                           50U,
                           RF_LINK_SNIFF_RSSI_THR_DEFAULT,
                           &rssi,
                           &ts);
    assert(ret == -1);
    assert(g_q.next_entry_calls == before_next + 1U);
    assert(rx_buf[0] == 0xDD);
    memset(&stats, 0xFF, sizeof(stats));
    rf_link_get_last_sniff_stats(&stats);
    assert(stats.total_steps == 1U);
    assert(stats.done_ok == 0U);
    assert(stats.done_idle == 0U);
    assert(stats.done_idle_timeout == 0U);
    assert(stats.done_rx_timeout == 0U);
    assert(stats.done_ended_empty == 0U);
    assert(stats.done_err == 1U);
    assert(stats.last_status == PROP_DONE_ENDED);
}

int main(void)
{
    mock_reset_rf_commands();
    mock_reset_state();

    test_uninitialized_apis();
    test_init_and_idempotency();
    test_rat_time_passthrough();
    test_set_channel_and_yield();
    test_send();
    test_recv_ts_normal_and_boundaries();
    test_recv_ts_statuses_and_drain();
    test_tx_then_rx();
    test_send_long_preamble();
    test_rx_sniff();

    printf("rf_link_test: PASS\n");
    return 0;
}
