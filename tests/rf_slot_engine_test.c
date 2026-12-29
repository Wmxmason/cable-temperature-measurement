#include <assert.h>
#include <limits.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <ti/devices/DeviceFamily.h>
#include DeviceFamily_constructPath(driverlib/rf_mailbox.h)
#include DeviceFamily_constructPath(driverlib/rf_prop_mailbox.h)
#include <ti/drivers/rf/RF.h>

#include "RFQueue.h"
#include "rf_slot_engine.h"
#include "smartrf_settings.h"
#include "smartrf_settings_lrm.h"
#include "time_wrap.h"

/* SmartRF 全局对象 mock（50 kbps 与 SL-LRM 双套基线）。 */
RF_Mode RF_prop;
rfc_CMD_PROP_RADIO_DIV_SETUP_t RF_cmdPropRadioDivSetup;
rfc_CMD_FS_t RF_cmdFs;
rfc_CMD_PROP_TX_t RF_cmdPropTx;
rfc_CMD_PROP_RX_t RF_cmdPropRx;
rfc_CMD_PROP_RX_SNIFF_t RF_cmdPropRxSniff;
uint32_t pOverrides[1];

RF_Mode RF_prop_sl_lr;
rfc_CMD_PROP_RADIO_DIV_SETUP_t RF_cmdPropRadioDivSetup_sl_lr;
rfc_CMD_FS_t RF_cmdFs_sl_lr;
rfc_CMD_PROP_TX_t RF_cmdPropTx_sl_lr;
rfc_CMD_PROP_RX_t RF_cmdPropRx_sl_lr;
uint32_t pOverrides_sl_lr[1];

#define MOCK_QUEUE_CAPACITY  2U
#define MOCK_HANDLE_50K      ((RF_Handle)(uintptr_t)0x1001U)
#define MOCK_HANDLE_LRM      ((RF_Handle)(uintptr_t)0x2002U)

typedef struct
{
    uint8_t define_ret;
    uint32_t define_calls;
    uint8_t head;
    uint8_t *entries[MOCK_QUEUE_CAPACITY];
    uint8_t entry_count;
} mock_queue_state_t;

typedef struct
{
    bool fail_open_50k;
    bool fail_open_lrm;
    uint32_t open_calls;
    uint32_t close_calls;
    RF_Handle last_close_handle;
    RF_Mode *opened_modes[4];
    RF_RadioSetup *opened_setups[4];
    uint32_t yield_calls;
    RF_Handle last_yield_handle;
    uint32_t fs_calls;
    uint32_t run_cmd_calls;
    RF_Handle last_run_handle;
    uint16_t last_head_cmd_no;
    uint32_t mock_rat_time;
    uint32_t fs_dt_ticks;
    uint32_t cs_dt_ticks;
    uint32_t tx_dt_ticks;
    uint32_t rx_dt_ticks;
    uint16_t next_fs_status;
    uint16_t next_cs_status;
    uint16_t next_tx_status;
    uint16_t next_rx_status;
    bool cs_executed;
    bool tx_executed;
    bool rx_executed;
    bool tx_adv_executed;
    bool inject_rx_on_run;
    uint8_t inject_pkt_len;
    uint8_t inject_payload[RF_SLOT_MAX_PAYLOAD + 4U];
    int8_t inject_rssi;
    uint32_t inject_rat_tick;
    uint8_t inject_status_byte;
    uint8_t inject_entry_status;
    rfc_CMD_FS_t captured_fs;
    rfc_CMD_PROP_CS_t captured_cs;
    rfc_CMD_PROP_TX_t captured_tx;
    rfc_CMD_PROP_TX_ADV_t captured_tx_adv;
    rfc_CMD_PROP_RX_t captured_rx;
    uint8_t captured_tx_adv_bytes[RF_SLOT_MAX_PAYLOAD + 1U];
    uint8_t captured_tx_payload[RF_SLOT_MAX_PAYLOAD];
    uint8_t captured_tx_len;
    bool cs_pnext_nonzero;
    bool tx_pnext_nonzero;
    bool rx_pnext_nonzero;
    uint8_t *captured_rx_poutput;
    dataQueue_t *captured_rx_pqueue;
} mock_rf_state_t;

static mock_queue_state_t g_q;
static mock_rf_state_t g_rf;
static uint8_t g_fake_entry_storage[MOCK_QUEUE_CAPACITY][160];

static void mock_reset_baselines(void)
{
    memset(&RF_prop, 0, sizeof(RF_prop));
    memset(&RF_cmdPropRadioDivSetup, 0, sizeof(RF_cmdPropRadioDivSetup));
    memset(&RF_cmdFs, 0, sizeof(RF_cmdFs));
    memset(&RF_cmdPropTx, 0, sizeof(RF_cmdPropTx));
    memset(&RF_cmdPropRx, 0, sizeof(RF_cmdPropRx));
    memset(&RF_cmdPropRxSniff, 0, sizeof(RF_cmdPropRxSniff));

    RF_prop.rfMode = RF_MODE_PROPRIETARY_SUB_1;
    RF_cmdFs.commandNo = CMD_FS;
    RF_cmdFs.frequency = 433U;
    RF_cmdFs.fractFreq = 0x3333U;
    RF_cmdPropTx.commandNo = CMD_PROP_TX;
    RF_cmdPropTx.syncWord = 0x930B51DEU;
    RF_cmdPropTx.pktConf.bUseCrc = 1U;
    RF_cmdPropTx.pktConf.bVarLen = 1U;
    RF_cmdPropRx.commandNo = CMD_PROP_RX;
    RF_cmdPropRx.syncWord = 0x930B51DEU;
    RF_cmdPropRx.pktConf.bUseCrc = 1U;
    RF_cmdPropRx.pktConf.bVarLen = 1U;

    memset(&RF_prop_sl_lr, 0, sizeof(RF_prop_sl_lr));
    memset(&RF_cmdPropRadioDivSetup_sl_lr,
           0,
           sizeof(RF_cmdPropRadioDivSetup_sl_lr));
    memset(&RF_cmdFs_sl_lr, 0, sizeof(RF_cmdFs_sl_lr));
    memset(&RF_cmdPropTx_sl_lr, 0, sizeof(RF_cmdPropTx_sl_lr));
    memset(&RF_cmdPropRx_sl_lr, 0, sizeof(RF_cmdPropRx_sl_lr));

    RF_prop_sl_lr.rfMode = RF_MODE_PROPRIETARY_SUB_1;
    RF_cmdFs_sl_lr.commandNo = CMD_FS;
    RF_cmdFs_sl_lr.frequency = 433U;
    RF_cmdFs_sl_lr.fractFreq = 0x3333U;
    RF_cmdPropTx_sl_lr.commandNo = CMD_PROP_TX;
    RF_cmdPropTx_sl_lr.syncWord = SMARTRF_LRM_SYNC_WORD;
    RF_cmdPropTx_sl_lr.pktConf.bUseCrc = 1U;
    RF_cmdPropTx_sl_lr.pktConf.bVarLen = 1U;
    RF_cmdPropRx_sl_lr.commandNo = CMD_PROP_RX;
    RF_cmdPropRx_sl_lr.syncWord = SMARTRF_LRM_SYNC_WORD;
    RF_cmdPropRx_sl_lr.pktConf.bUseCrc = 1U;
    RF_cmdPropRx_sl_lr.pktConf.bVarLen = 1U;
}

static void mock_assert_baselines_untouched(void)
{
    assert(RF_cmdFs.pNextOp == NULL);
    assert(RF_cmdFs.frequency == 433U);
    assert(RF_cmdFs.fractFreq == 0x3333U);
    assert(RF_cmdPropTx.pNextOp == NULL);
    assert(RF_cmdPropTx.pPkt == NULL);
    assert(RF_cmdPropRx.pNextOp == NULL);
    assert(RF_cmdPropRx.pQueue == NULL);
    assert(RF_cmdPropRx.pOutput == NULL);
    assert(RF_cmdFs_sl_lr.pNextOp == NULL);
    assert(RF_cmdPropTx_sl_lr.pNextOp == NULL);
    assert(RF_cmdPropTx_sl_lr.pPkt == NULL);
    assert(RF_cmdPropRx_sl_lr.pNextOp == NULL);
    assert(RF_cmdPropRx_sl_lr.pQueue == NULL);
    assert(RF_cmdPropRx_sl_lr.pOutput == NULL);
}

static void mock_reset_all(void)
{
    uint8_t i;

    mock_reset_baselines();
    memset(&g_q, 0, sizeof(g_q));
    memset(&g_rf, 0, sizeof(g_rf));
    memset(g_fake_entry_storage, 0, sizeof(g_fake_entry_storage));

    g_q.entry_count = MOCK_QUEUE_CAPACITY;
    for (i = 0U; i < MOCK_QUEUE_CAPACITY; i++)
    {
        g_q.entries[i] = g_fake_entry_storage[i];
    }

    g_rf.next_fs_status = DONE_OK;
    g_rf.next_cs_status = PROP_DONE_IDLE;
    g_rf.next_tx_status = PROP_DONE_OK;
    g_rf.next_rx_status = PROP_DONE_OK;
    g_rf.inject_entry_status = DATA_ENTRY_FINISHED;
    g_rf.fs_dt_ticks = 1200U;
    g_rf.cs_dt_ticks = 8000U;
    g_rf.tx_dt_ticks = 60000U;
    g_rf.rx_dt_ticks = 8000U;
}

static void mock_reset_exec_flags(void)
{
    g_rf.cs_executed = false;
    g_rf.tx_executed = false;
    g_rf.rx_executed = false;
    g_rf.tx_adv_executed = false;
    g_rf.cs_pnext_nonzero = false;
    g_rf.tx_pnext_nonzero = false;
    g_rf.rx_pnext_nonzero = false;
    g_rf.captured_tx_len = 0U;
    memset(&g_rf.captured_cs, 0, sizeof(g_rf.captured_cs));
    memset(&g_rf.captured_tx, 0, sizeof(g_rf.captured_tx));
    memset(&g_rf.captured_tx_adv, 0, sizeof(g_rf.captured_tx_adv));
    memset(&g_rf.captured_rx, 0, sizeof(g_rf.captured_rx));
    memset(g_rf.captured_tx_payload, 0, sizeof(g_rf.captured_tx_payload));
    memset(g_rf.captured_tx_adv_bytes, 0, sizeof(g_rf.captured_tx_adv_bytes));
}

static void mock_write_rx_entry(uint8_t idx,
                                uint8_t entry_status,
                                const uint8_t *payload,
                                uint8_t pkt_len,
                                int8_t rssi,
                                uint32_t rat_tick,
                                uint8_t status_byte)
{
    rfc_dataEntryGeneral_t *entry;
    uint8_t *data;

    entry = (rfc_dataEntryGeneral_t *)g_q.entries[idx];
    entry->status = entry_status;
    entry->length = (uint16_t)(pkt_len + 7U);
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
    data[6U + pkt_len] = status_byte;
}

uint8_t RFQueue_defineQueue(dataQueue_t *queue,
                            uint8_t *buf,
                            uint16_t buf_len,
                            uint8_t numEntries,
                            uint16_t length)
{
    g_q.define_calls++;
    assert(queue != NULL);
    assert(buf != NULL);
    assert(buf_len > 0U);
    assert(numEntries == MOCK_QUEUE_CAPACITY);
    assert(length == (RF_SLOT_MAX_PAYLOAD + 7U));
    return g_q.define_ret;
}

rfc_dataEntryGeneral_t *RFQueue_getDataEntry(void)
{
    return (rfc_dataEntryGeneral_t *)g_q.entries[g_q.head];
}

uint8_t RFQueue_nextEntry(void)
{
    rfc_dataEntryGeneral_t *entry;

    entry = (rfc_dataEntryGeneral_t *)g_q.entries[g_q.head];
    entry->status = DATA_ENTRY_PENDING;
    g_q.head = (uint8_t)((g_q.head + 1U) % g_q.entry_count);
    return 0U;
}

void RF_Params_init(RF_Params *params)
{
    assert(params != NULL);
    memset(params, 0, sizeof(*params));
}

RF_Handle RF_open(RF_Object *pObj,
                  RF_Mode *pRfMode,
                  RF_RadioSetup *pRadioSetup,
                  RF_Params *params)
{
    uint32_t idx;

    assert(pObj != NULL);
    assert(pRfMode != NULL);
    assert(pRadioSetup != NULL);
    assert(params != NULL);

    idx = g_rf.open_calls++;
    if (idx < 4U)
    {
        g_rf.opened_modes[idx] = pRfMode;
        g_rf.opened_setups[idx] = pRadioSetup;
    }

    if (pRfMode == &RF_prop)
    {
        return g_rf.fail_open_50k ? NULL : MOCK_HANDLE_50K;
    }
    if (pRfMode == &RF_prop_sl_lr)
    {
        return g_rf.fail_open_lrm ? NULL : MOCK_HANDLE_LRM;
    }
    return NULL;
}

void RF_close(RF_Handle h)
{
    g_rf.close_calls++;
    g_rf.last_close_handle = h;
}

void RF_yield(RF_Handle h)
{
    g_rf.yield_calls++;
    g_rf.last_yield_handle = h;
}

uint32_t RF_getCurrentTime(void)
{
    return g_rf.mock_rat_time;
}

static bool mock_cs_is_true(uint16_t status)
{
    return (status == PROP_DONE_BUSY || status == PROP_DONE_BUSYTIMEOUT);
}

static bool mock_cs_is_false(uint16_t status)
{
    return (status == PROP_DONE_IDLE || status == PROP_DONE_IDLETIMEOUT);
}

RF_EventMask RF_runCmd(RF_Handle h,
                       RF_Op *pOp,
                       RF_Priority ePri,
                       RF_Callback pCb,
                       RF_EventMask bmEvent)
{
    RF_Op *cur;
    uint32_t steps;

    (void)ePri;
    (void)pCb;
    (void)bmEvent;

    assert(h == MOCK_HANDLE_50K || h == MOCK_HANDLE_LRM);
    assert(pOp != NULL);

    g_rf.run_cmd_calls++;
    g_rf.last_run_handle = h;
    g_rf.last_head_cmd_no = pOp->commandNo;

    cur = pOp;
    steps = 0U;
    while (cur != NULL && steps < 8U)
    {
        steps++;
        if (cur->commandNo == CMD_FS)
        {
            rfc_CMD_FS_t *fs;

            fs = (rfc_CMD_FS_t *)cur;
            g_rf.fs_calls++;
            g_rf.captured_fs = *fs;
            fs->status = g_rf.next_fs_status;
            g_rf.mock_rat_time += g_rf.fs_dt_ticks;
            break;
        }
        else if (cur->commandNo == CMD_PROP_CS)
        {
            rfc_CMD_PROP_CS_t *cs;

            cs = (rfc_CMD_PROP_CS_t *)cur;
            g_rf.cs_executed = true;
            g_rf.captured_cs = *cs;
            g_rf.cs_pnext_nonzero = (cs->pNextOp != NULL);
            cs->status = g_rf.next_cs_status;
            g_rf.mock_rat_time += g_rf.cs_dt_ticks;

            if (cs->condition.rule == COND_STOP_ON_TRUE)
            {
                if (mock_cs_is_true(cs->status) ||
                    !mock_cs_is_false(cs->status))
                {
                    break;
                }
                cur = cs->pNextOp;
                continue;
            }
            break;
        }
        else if (cur->commandNo == CMD_PROP_TX)
        {
            rfc_CMD_PROP_TX_t *tx;

            tx = (rfc_CMD_PROP_TX_t *)cur;
            g_rf.tx_executed = true;
            g_rf.captured_tx = *tx;
            g_rf.tx_pnext_nonzero = (tx->pNextOp != NULL);
            g_rf.captured_tx_len = tx->pktLen;
            if (tx->pPkt != NULL && tx->pktLen <= RF_SLOT_MAX_PAYLOAD)
            {
                memcpy(g_rf.captured_tx_payload, tx->pPkt, tx->pktLen);
            }
            tx->status = g_rf.next_tx_status;
            g_rf.mock_rat_time += g_rf.tx_dt_ticks;

            if (tx->condition.rule == COND_STOP_ON_FALSE &&
                tx->status == PROP_DONE_OK)
            {
                cur = tx->pNextOp;
                continue;
            }
            break;
        }
        else if (cur->commandNo == CMD_PROP_TX_ADV)
        {
            rfc_CMD_PROP_TX_ADV_t *txa;

            txa = (rfc_CMD_PROP_TX_ADV_t *)cur;
            g_rf.tx_adv_executed = true;
            g_rf.captured_tx_adv = *txa;
            if (txa->pPkt != NULL &&
                txa->pktLen <= (RF_SLOT_MAX_PAYLOAD + 1U))
            {
                memcpy(g_rf.captured_tx_adv_bytes, txa->pPkt, txa->pktLen);
            }
            txa->status = g_rf.next_tx_status;
            g_rf.mock_rat_time += g_rf.tx_dt_ticks;
            break;
        }
        else if (cur->commandNo == CMD_PROP_RX)
        {
            rfc_CMD_PROP_RX_t *rx;

            rx = (rfc_CMD_PROP_RX_t *)cur;
            g_rf.rx_executed = true;
            g_rf.captured_rx = *rx;
            g_rf.rx_pnext_nonzero = (rx->pNextOp != NULL);
            g_rf.captured_rx_poutput = rx->pOutput;
            g_rf.captured_rx_pqueue = rx->pQueue;
            if (g_rf.inject_rx_on_run)
            {
                mock_write_rx_entry(g_q.head,
                                    g_rf.inject_entry_status,
                                    g_rf.inject_payload,
                                    g_rf.inject_pkt_len,
                                    g_rf.inject_rssi,
                                    g_rf.inject_rat_tick,
                                    g_rf.inject_status_byte);
            }
            rx->status = g_rf.next_rx_status;
            g_rf.mock_rat_time += g_rf.rx_dt_ticks;
            break;
        }
        else
        {
            assert(0 && "Unexpected RF commandNo");
        }
    }

    return 0ULL;
}

static void test_group1_init_and_rollback(void)
{
    rf_slot_tx_result_t tx_res;
    rf_slot_rx_result_t rx_res;
    rf_slot_stats_t stats;
    uint8_t dummy[8];

    mock_reset_all();
    assert(!rf_slot_is_initialized());
    assert(!rf_slot_prepare(RF_SLOT_PHY_50K, 0U));
    assert(rf_slot_pipe_tx_ack(0U, 0U, false, dummy, 4U, dummy, 8U, &tx_res) ==
           RF_SLOT_TX_ERR);
    assert(tx_res.status == RF_SLOT_TX_ERR);
    assert(rf_slot_pipe_rx_data(0U, 0U, dummy, 8U, &rx_res) == RF_SLOT_RX_ERR);
    assert(rx_res.status == RF_SLOT_RX_ERR);
    assert(!rf_slot_pipe_tx_ack_reply(dummy, 4U, NULL));
    assert(!rf_slot_wbyp_tx_ack_reply(dummy, 4U, NULL));
    assert(!rf_slot_local_tx_now(dummy, 4U));
    rf_slot_yield();
    assert(g_rf.yield_calls == 0U);

    /* 队列定义失败。 */
    g_q.define_ret = 1U;
    assert(!rf_slot_init());
    assert(!rf_slot_is_initialized());
    assert(g_rf.open_calls == 0U);
    g_q.define_ret = 0U;

    /* 首个 RF_open(50k) 失败。 */
    g_rf.fail_open_50k = true;
    assert(!rf_slot_init());
    assert(!rf_slot_is_initialized());
    assert(g_rf.close_calls == 0U);
    g_rf.fail_open_50k = false;

    /* 第二个 RF_open(LRM) 失败，必须回滚关闭 50k 句柄。 */
    mock_reset_all();
    g_rf.fail_open_lrm = true;
    assert(!rf_slot_init());
    assert(!rf_slot_is_initialized());
    assert(g_rf.open_calls == 2U);
    assert(g_rf.close_calls == 1U);
    assert(g_rf.last_close_handle == MOCK_HANDLE_50K);
    assert(g_rf.opened_modes[0] == &RF_prop);
    assert(g_rf.opened_modes[1] == &RF_prop_sl_lr);
    assert(g_rf.opened_setups[0] == (RF_RadioSetup *)&RF_cmdPropRadioDivSetup);
    assert(g_rf.opened_setups[1] ==
           (RF_RadioSetup *)&RF_cmdPropRadioDivSetup_sl_lr);

    /* 正常双句柄初始化及幂等重入。 */
    mock_reset_all();
    assert(rf_slot_init());
    assert(rf_slot_is_initialized());
    assert(g_rf.open_calls == 2U);
    assert(g_rf.close_calls == 0U);
    assert(rf_slot_init());
    assert(g_rf.open_calls == 2U);

    rf_slot_get_stats(&stats);
    assert(stats.min_50k_tail_margin_ticks == INT32_MAX);
    assert(stats.max_wbyp_rtt_ticks == 0U);
    assert(stats.rf_errors == 0U);
    mock_assert_baselines_untouched();
}

static void test_group2_prepare_phy_switching(void)
{
    static const uint16_t exp_freq[4] = { 433U, 433U, 434U, 434U };
    static const uint16_t exp_fract[4] = { 0x3333U, 0x999AU, 0x0000U, 0x6666U };
    rf_slot_stats_t stats;
    uint8_t ch;

    rf_slot_reset_stats();
    g_rf.fs_calls = 0U;
    g_rf.yield_calls = 0U;
    g_rf.mock_rat_time = 10000U;
    g_rf.fs_dt_ticks = 1400U;

    /* 信道 0..3 映射与频综锁定校验。 */
    for (ch = 0U; ch < RF_SLOT_CHANNEL_COUNT; ch++)
    {
        assert(rf_slot_prepare(RF_SLOT_PHY_50K, ch));
        assert(g_rf.captured_fs.frequency == exp_freq[ch]);
        assert(g_rf.captured_fs.fractFreq == exp_fract[ch]);
        assert(g_rf.last_run_handle == MOCK_HANDLE_50K);
        assert(rf_slot_active_phy() == RF_SLOT_PHY_50K);
    }
    assert(g_rf.fs_calls == 4U);

    /* 同 PHY 同信道命中缓存，跳过 CMD_FS。 */
    assert(rf_slot_prepare(RF_SLOT_PHY_50K, 3U));
    assert(g_rf.fs_calls == 4U);

    /* 50k -> LRM 切换：先 yield 50k，再用 LRM 句柄锁频。 */
    g_rf.fs_dt_ticks = 2200U;
    assert(rf_slot_prepare(RF_SLOT_PHY_LRM, 2U));
    assert(g_rf.yield_calls == 1U);
    assert(g_rf.last_yield_handle == MOCK_HANDLE_50K);
    assert(g_rf.last_run_handle == MOCK_HANDLE_LRM);
    assert(g_rf.captured_fs.frequency == 434U);
    assert(g_rf.captured_fs.fractFreq == 0x0000U);
    assert(rf_slot_active_phy() == RF_SLOT_PHY_LRM);
    assert(g_rf.fs_calls == 5U);

    /* LRM -> 50k 切回。 */
    g_rf.fs_dt_ticks = 1800U;
    assert(rf_slot_prepare(RF_SLOT_PHY_50K, 0U));
    assert(g_rf.yield_calls == 2U);
    assert(g_rf.last_yield_handle == MOCK_HANDLE_LRM);
    assert(g_rf.last_run_handle == MOCK_HANDLE_50K);
    assert(rf_slot_active_phy() == RF_SLOT_PHY_50K);
    assert(g_rf.fs_calls == 6U);

    /* yield 后频综缓存必须失效，下次 prepare 必须重跑 CMD_FS。 */
    rf_slot_yield();
    assert(g_rf.yield_calls == 3U);
    assert(g_rf.last_yield_handle == MOCK_HANDLE_50K);
    assert(rf_slot_prepare(RF_SLOT_PHY_50K, 0U));
    assert(g_rf.fs_calls == 7U);

    /* 非法信道与非法 PHY 拒绝。 */
    assert(!rf_slot_prepare(RF_SLOT_PHY_50K, 4U));
    assert(!rf_slot_prepare((rf_slot_phy_t)9U, 0U));

    /* CMD_FS 失败处理。 */
    g_rf.next_fs_status = ERROR_SYNTH_PROG;
    assert(!rf_slot_prepare(RF_SLOT_PHY_LRM, 1U));
    g_rf.next_fs_status = DONE_OK;

    rf_slot_get_stats(&stats);
    assert(stats.phy_switches_50k == 2U);
    assert(stats.phy_switches_lrm == 1U);
    assert(stats.last_phy_switch_ticks == 1800U);
    assert(stats.max_phy_switch_ticks == 2200U);
    assert(stats.rf_errors == 1U);
    mock_assert_baselines_untouched();
}

static void test_group3_pipe_tx_ack_standard(void)
{
    uint8_t tx_buf[91];
    uint8_t ack_buf[16];
    uint8_t exp_ack[6] = { 0xA5U, 0x11U, 0x22U, 0x33U, 0x44U, 0x55U };
    rf_slot_tx_result_t res;
    rf_slot_stats_t stats;
    uint32_t i;
    uint32_t slot_start;

    for (i = 0U; i < sizeof(tx_buf); i++)
    {
        tx_buf[i] = (uint8_t)(i + 1U);
    }

    rf_slot_reset_stats();
    assert(rf_slot_prepare(RF_SLOT_PHY_50K, 1U));

    /* 正常 91 B AGG_DATA + 6 B CHAIN_ACK（含 32 位 RAT 跨零回绕）。 */
    slot_start = 0xFFFF0000U;
    g_rf.mock_rat_time = slot_start + RF_SLOT_PRE_GUARD_TICKS;
    g_rf.tx_dt_ticks = 64000U;
    g_rf.rx_dt_ticks = 12000U;
    g_rf.next_tx_status = PROP_DONE_OK;
    g_rf.next_rx_status = PROP_DONE_OK;
    g_rf.inject_rx_on_run = true;
    g_rf.inject_entry_status = DATA_ENTRY_FINISHED;
    g_rf.inject_pkt_len = 6U;
    memcpy(g_rf.inject_payload, exp_ack, 6U);
    g_rf.inject_rssi = (int8_t)(-67);
    g_rf.inject_rat_tick = 0x00004321U;

    mock_reset_exec_flags();
    assert(rf_slot_pipe_tx_ack(1U,
                               slot_start,
                               false,
                               tx_buf,
                               91U,
                               ack_buf,
                               sizeof(ack_buf),
                               &res) == RF_SLOT_TX_ACK_OK);

    assert(g_rf.last_head_cmd_no == CMD_PROP_TX);
    assert(!g_rf.cs_executed);
    assert(g_rf.tx_executed);
    assert(g_rf.rx_executed);
    assert(g_rf.tx_pnext_nonzero);
    assert(!g_rf.rx_pnext_nonzero);
    assert(g_rf.captured_tx.startTrigger.triggerType == TRIG_ABSTIME);
    assert(g_rf.captured_tx.startTrigger.pastTrig == 1U);
    assert(g_rf.captured_tx.startTime == (slot_start + 11200U));
    assert(g_rf.captured_tx.pktConf.bFsOff == 0U);
    assert(g_rf.captured_tx.condition.rule == COND_STOP_ON_FALSE);
    assert(g_rf.captured_tx_len == 91U);
    assert(memcmp(g_rf.captured_tx_payload, tx_buf, 91U) == 0);
    assert(g_rf.captured_rx.startTrigger.triggerType == TRIG_REL_PREVEND);
    assert(g_rf.captured_rx.startTrigger.pastTrig == 1U);
    assert(g_rf.captured_rx.endTrigger.triggerType == TRIG_REL_START);
    assert(g_rf.captured_rx.endTime == 22000U);
    assert(g_rf.captured_rx.pktConf.bFsOff == 0U);

    assert(res.status == RF_SLOT_TX_ACK_OK);
    assert(res.ack_len == 6U);
    assert(memcmp(ack_buf, exp_ack, 6U) == 0);
    assert(res.ack_rssi_dbm == (int8_t)(-67));
    assert(res.ack_sfd_rat == 0x00004321U);
    assert(res.tail_margin_ticks == 32800);
    assert(res.tail_margin_ticks >= (int32_t)RF_SLOT_TAIL_MARGIN_GATE_TICKS);
    assert(res.wbyp_rtt_ticks == 0U);
    assert(res.lbt_cs_status == 0U);
    assert(res.tx_cmd_status == PROP_DONE_OK);
    assert(res.rx_cmd_status == PROP_DONE_OK);

    /* ACK 超时 -> RF_SLOT_TX_NO_ACK。 */
    g_rf.inject_rx_on_run = false;
    g_rf.next_rx_status = PROP_DONE_RXTIMEOUT;
    g_rf.mock_rat_time = 200000U;
    mock_reset_exec_flags();
    assert(rf_slot_pipe_tx_ack(1U,
                               200000U,
                               false,
                               tx_buf,
                               91U,
                               ack_buf,
                               sizeof(ack_buf),
                               &res) == RF_SLOT_TX_NO_ACK);
    assert(res.status == RF_SLOT_TX_NO_ACK);

    /* TX 失败 -> RF_SLOT_TX_ERR，且 RX 不得执行。 */
    g_rf.next_tx_status = PROP_ERROR_TXUNF;
    g_rf.next_rx_status = PROP_DONE_OK;
    mock_reset_exec_flags();
    assert(rf_slot_pipe_tx_ack(1U,
                               400000U,
                               false,
                               tx_buf,
                               91U,
                               ack_buf,
                               sizeof(ack_buf),
                               &res) == RF_SLOT_TX_ERR);
    assert(g_rf.tx_executed);
    assert(!g_rf.rx_executed);

    rf_slot_get_stats(&stats);
    assert(stats.slot_tx_ok == 1U);
    assert(stats.slot_tx_no_ack == 1U);
    assert(stats.min_50k_tail_margin_ticks == 32800);
    assert(stats.rf_errors == 1U);
    mock_assert_baselines_untouched();
}

static void test_group4_pipe_tx_ack_s1_lbt(void)
{
    uint8_t tx_buf[91];
    uint8_t ack_buf[16];
    uint8_t exp_ack[6] = { 0x5AU, 0x01U, 0x02U, 0x03U, 0x04U, 0x05U };
    uint16_t idle_statuses[2] = { PROP_DONE_IDLE, PROP_DONE_IDLETIMEOUT };
    uint16_t busy_statuses[2] = { PROP_DONE_BUSY, PROP_DONE_BUSYTIMEOUT };
    rf_slot_tx_result_t res;
    rf_slot_stats_t stats;
    uint32_t slot_start;
    uint8_t i;

    memset(tx_buf, 0x42, sizeof(tx_buf));
    rf_slot_reset_stats();
    assert(rf_slot_prepare(RF_SLOT_PHY_50K, 2U));

    /* IDLE / IDLETIMEOUT：执行完整 CS -> TX -> RX 三级链。 */
    for (i = 0U; i < 2U; i++)
    {
        slot_start = 500000U + (i * RF_SLOT_MICROSLOT_TICKS);
        g_rf.mock_rat_time = slot_start + RF_SLOT_S1_LBT_START_TICKS;
        g_rf.cs_dt_ticks = 8000U;
        g_rf.tx_dt_ticks = 64000U;
        g_rf.rx_dt_ticks = 12000U;
        g_rf.next_cs_status = idle_statuses[i];
        g_rf.next_tx_status = PROP_DONE_OK;
        g_rf.next_rx_status = PROP_DONE_OK;
        g_rf.inject_rx_on_run = true;
        g_rf.inject_pkt_len = 6U;
        memcpy(g_rf.inject_payload, exp_ack, 6U);
        g_rf.inject_rssi = (int8_t)(-72);
        g_rf.inject_rat_tick = slot_start + 78000U;

        mock_reset_exec_flags();
        assert(rf_slot_pipe_tx_ack(2U,
                                   slot_start,
                                   true,
                                   tx_buf,
                                   91U,
                                   ack_buf,
                                   sizeof(ack_buf),
                                   &res) == RF_SLOT_TX_ACK_OK);

        assert(g_rf.last_head_cmd_no == CMD_PROP_CS);
        assert(g_rf.cs_executed);
        assert(g_rf.tx_executed);
        assert(g_rf.rx_executed);
        assert(g_rf.cs_pnext_nonzero);
        assert(g_rf.captured_cs.startTrigger.triggerType == TRIG_ABSTIME);
        assert(g_rf.captured_cs.startTrigger.pastTrig == 1U);
        assert(g_rf.captured_cs.startTime == (slot_start + 3200U));
        assert(g_rf.captured_cs.condition.rule == COND_STOP_ON_TRUE);
        assert(g_rf.captured_cs.condition.nSkip == 0U);
        assert(g_rf.captured_cs.csFsConf.bFsOffIdle == 0U);
        assert(g_rf.captured_cs.csFsConf.bFsOffBusy == 0U);
        assert(g_rf.captured_cs.csConf.bEnaRssi == 1U);
        assert(g_rf.captured_cs.csConf.bEnaCorr == 0U);
        assert(g_rf.captured_cs.csConf.operation == 0U);
        assert(g_rf.captured_cs.csConf.busyOp == 1U);
        assert(g_rf.captured_cs.csConf.idleOp == 0U);
        assert(g_rf.captured_cs.csConf.timeoutRes == 1U);
        assert(g_rf.captured_cs.rssiThr == (int8_t)(-95));
        assert(g_rf.captured_cs.numRssiIdle == 1U);
        assert(g_rf.captured_cs.numRssiBusy == 2U);
        assert(g_rf.captured_cs.corrPeriod == 0U);
        assert(g_rf.captured_cs.csEndTrigger.triggerType == TRIG_REL_START);
        assert(g_rf.captured_cs.csEndTrigger.pastTrig == 1U);
        assert(g_rf.captured_cs.csEndTime == 8000U);
        assert(g_rf.captured_tx.startTrigger.triggerType == TRIG_NOW);
        assert(g_rf.captured_tx.startTime == 0U);
        assert(res.lbt_cs_status == idle_statuses[i]);
        assert(res.ack_len == 6U);
    }

    /* BUSY / BUSYTIMEOUT：COND_STOP_ON_TRUE 中止，TX/RX 不得执行。 */
    for (i = 0U; i < 2U; i++)
    {
        slot_start = 900000U + (i * RF_SLOT_MICROSLOT_TICKS);
        g_rf.next_cs_status = busy_statuses[i];
        g_rf.inject_rx_on_run = false;

        mock_reset_exec_flags();
        assert(rf_slot_pipe_tx_ack(2U,
                                   slot_start,
                                   true,
                                   tx_buf,
                                   91U,
                                   ack_buf,
                                   sizeof(ack_buf),
                                   &res) == RF_SLOT_TX_LBT_BUSY);
        assert(g_rf.cs_executed);
        assert(!g_rf.tx_executed);
        assert(!g_rf.rx_executed);
        assert(res.status == RF_SLOT_TX_LBT_BUSY);
        assert(res.lbt_cs_status == busy_statuses[i]);
    }

    rf_slot_get_stats(&stats);
    assert(stats.slot_tx_ok == 2U);
    assert(stats.slot_tx_lbt_busy == 2U);
    assert(stats.rf_errors == 0U);
    mock_assert_baselines_untouched();
}

static void test_group5_pipe_rx_and_ack_reply(void)
{
    uint8_t rx_buf[100];
    uint8_t exp_pkt[91];
    uint8_t ack_pkt[6] = { 0xC1U, 0x00U, 0x01U, 0x02U, 0x03U, 0x04U };
    rf_slot_rx_result_t res;
    rf_slot_stats_t stats;
    uint32_t slot_start;
    uint32_t tx_done_rat;
    uint32_t i;

    for (i = 0U; i < sizeof(exp_pkt); i++)
    {
        exp_pkt[i] = (uint8_t)(0xA0U + i);
    }

    rf_slot_reset_stats();
    slot_start = 1200000U;
    g_rf.mock_rat_time = slot_start + 3000U;
    g_rf.next_rx_status = PROP_DONE_OK;
    g_rf.inject_rx_on_run = true;
    g_rf.inject_entry_status = DATA_ENTRY_FINISHED;
    g_rf.inject_pkt_len = 91U;
    memcpy(g_rf.inject_payload, exp_pkt, 91U);
    g_rf.inject_rssi = (int8_t)(-81);
    g_rf.inject_rat_tick = slot_start + 15432U;

    mock_reset_exec_flags();
    assert(rf_slot_pipe_rx_data(0U,
                                slot_start,
                                rx_buf,
                                sizeof(rx_buf),
                                &res) == RF_SLOT_RX_OK);
    assert(g_rf.captured_rx.startTrigger.triggerType == TRIG_ABSTIME);
    assert(g_rf.captured_rx.startTrigger.pastTrig == 1U);
    assert(g_rf.captured_rx.startTime == (slot_start + 3200U));
    assert(g_rf.captured_rx.endTrigger.triggerType == TRIG_ABSTIME);
    assert(g_rf.captured_rx.endTime == (slot_start + 76800U));
    assert(g_rf.captured_rx.pktConf.bFsOff == 0U);
    assert(res.rx_len == 91U);
    assert(memcmp(rx_buf, exp_pkt, 91U) == 0);
    assert(res.rx_rssi_dbm == (int8_t)(-81));
    assert(res.rx_sfd_rat == (slot_start + 15432U));

    /* PROP_DONE_ENDED 带已完成帧 -> RF_SLOT_RX_OK。 */
    g_rf.next_rx_status = PROP_DONE_ENDED;
    g_rf.inject_rx_on_run = true;
    g_rf.inject_entry_status = DATA_ENTRY_FINISHED;
    assert(rf_slot_pipe_rx_data(0U,
                                slot_start,
                                rx_buf,
                                sizeof(rx_buf),
                                &res) == RF_SLOT_RX_OK);

    /* PROP_DONE_ENDED 空数据项 -> RF_SLOT_RX_TIMEOUT。 */
    g_rf.inject_entry_status = DATA_ENTRY_ACTIVE;
    assert(rf_slot_pipe_rx_data(0U,
                                slot_start,
                                rx_buf,
                                sizeof(rx_buf),
                                &res) == RF_SLOT_RX_TIMEOUT);

    /* RX_TIMEOUT。 */
    g_rf.inject_rx_on_run = false;
    g_rf.next_rx_status = PROP_DONE_RXTIMEOUT;
    assert(rf_slot_pipe_rx_data(0U,
                                slot_start,
                                rx_buf,
                                sizeof(rx_buf),
                                &res) == RF_SLOT_RX_TIMEOUT);

    /* 免频综重锁快速回发 CHAIN_ACK。 */
    g_rf.fs_calls = 0U;
    g_rf.next_tx_status = PROP_DONE_OK;
    tx_done_rat = 0U;
    mock_reset_exec_flags();
    assert(rf_slot_pipe_tx_ack_reply(ack_pkt, 6U, &tx_done_rat));
    assert(g_rf.fs_calls == 0U);
    assert(g_rf.captured_tx.startTrigger.triggerType == TRIG_NOW);
    assert(g_rf.captured_tx.pktConf.bFsOff == 0U);
    assert(g_rf.captured_tx_len == 6U);
    assert(tx_done_rat != 0U);

    /* PHY 不匹配保护：切至 LRM 后拒绝 50k ACK 回复。 */
    assert(rf_slot_prepare(RF_SLOT_PHY_LRM, 0U));
    assert(!rf_slot_pipe_tx_ack_reply(ack_pkt, 6U, NULL));

    rf_slot_get_stats(&stats);
    assert(stats.slot_rx_ok == 2U);
    assert(stats.slot_rx_timeout == 2U);
    mock_assert_baselines_untouched();
}

static void test_group6_wbyp_lrm_tx_rx(void)
{
    uint8_t tx_buf[51];
    uint8_t rx_buf[64];
    uint8_t ack_buf[16];
    uint8_t exp_ack[6] = { 0xD1U, 0xD2U, 0xD3U, 0xD4U, 0xD5U, 0xD6U };
    rf_slot_tx_result_t tx_res;
    rf_slot_rx_result_t rx_res;
    rf_slot_stats_t stats;
    uint32_t wbyp_start;
    uint32_t tx_done_rat;

    memset(tx_buf, 0x7E, sizeof(tx_buf));
    assert(rf_slot_prepare(RF_SLOT_PHY_50K, 0U));
    rf_slot_reset_stats();

    /* 50k -> W_byp 自动切 LRM 句柄并发送 51 B AGG_DATA。 */
    wbyp_start = 2000000U;
    g_rf.mock_rat_time = wbyp_start;
    g_rf.fs_dt_ticks = 2000U;
    g_rf.tx_dt_ticks = 400000U;
    g_rf.rx_dt_ticks = 120000U;
    g_rf.next_tx_status = PROP_DONE_OK;
    g_rf.next_rx_status = PROP_DONE_OK;
    g_rf.inject_rx_on_run = true;
    g_rf.inject_entry_status = DATA_ENTRY_FINISHED;
    g_rf.inject_pkt_len = 6U;
    memcpy(g_rf.inject_payload, exp_ack, 6U);
    g_rf.inject_rssi = (int8_t)(-102);
    g_rf.inject_rat_tick = wbyp_start + 480000U;

    mock_reset_exec_flags();
    assert(rf_slot_wbyp_tx_ack(3U,
                               wbyp_start,
                               tx_buf,
                               51U,
                               ack_buf,
                               sizeof(ack_buf),
                               &tx_res) == RF_SLOT_TX_ACK_OK);
    assert(g_rf.last_run_handle == MOCK_HANDLE_LRM);
    assert(rf_slot_active_phy() == RF_SLOT_PHY_LRM);
    assert(g_rf.captured_tx.startTrigger.triggerType == TRIG_ABSTIME);
    assert(g_rf.captured_tx.startTime == (wbyp_start + 20000U));
    assert(g_rf.captured_rx.endTime == 180000U);
    assert(tx_res.wbyp_rtt_ticks == 522000U);
    assert(tx_res.wbyp_rtt_ticks <= RF_SLOT_WBYP_RTT_GATE_TICKS);
    assert(tx_res.ack_len == 6U);
    assert(tx_res.ack_rssi_dbm == (int8_t)(-102));

    /* LRM 接收窗口（+8000 .. +500000）+ 免重锁 LRM ACK 回复。 */
    g_rf.inject_pkt_len = 51U;
    memcpy(g_rf.inject_payload, tx_buf, 51U);
    g_rf.next_rx_status = PROP_DONE_OK;
    mock_reset_exec_flags();
    assert(rf_slot_wbyp_rx_data(3U,
                                wbyp_start,
                                rx_buf,
                                sizeof(rx_buf),
                                &rx_res) == RF_SLOT_RX_OK);
    assert(g_rf.captured_rx.startTime == (wbyp_start + 8000U));
    assert(g_rf.captured_rx.endTime == (wbyp_start + 500000U));
    assert(rx_res.rx_len == 51U);

    g_rf.fs_calls = 0U;
    tx_done_rat = 0U;
    assert(rf_slot_wbyp_tx_ack_reply(exp_ack, 6U, &tx_done_rat));
    assert(g_rf.fs_calls == 0U);
    assert(g_rf.last_run_handle == MOCK_HANDLE_LRM);
    assert(tx_done_rat != 0U);

    /* 切回 50k，验证 LRM 回复被 PHY 不匹配保护拦截。 */
    assert(rf_slot_prepare(RF_SLOT_PHY_50K, 0U));
    assert(!rf_slot_wbyp_tx_ack_reply(exp_ack, 6U, NULL));

    rf_slot_get_stats(&stats);
    assert(stats.wbyp_tx_ok == 1U);
    assert(stats.max_wbyp_rtt_ticks == 522000U);
    assert(stats.phy_switches_lrm == 1U);
    assert(stats.phy_switches_50k == 1U);
    mock_assert_baselines_untouched();
}

static void test_group7_local_helpers_and_guards(void)
{
    uint8_t bcn[20];
    uint8_t rx_buf[100];
    rf_slot_rx_result_t rx_res;
    rf_slot_tx_result_t tx_res;

    memset(bcn, 0x33, sizeof(bcn));
    g_rf.next_tx_status = PROP_DONE_OK;
    g_rf.next_rx_status = PROP_DONE_RXTIMEOUT;
    g_rf.inject_rx_on_run = false;

    /* AREA_BCN（TRIG_ABSTIME 与 TRIG_NOW）。 */
    mock_reset_exec_flags();
    assert(rf_slot_local_send_bcn(0U,
                                  3000000U,
                                  true,
                                  bcn,
                                  sizeof(bcn),
                                  RF_SLOT_LONG_PREAMBLE_MS));
    assert(g_rf.tx_adv_executed);
    assert(g_rf.captured_tx_adv.commandNo == CMD_PROP_TX_ADV);
    assert(g_rf.captured_tx_adv.startTrigger.triggerType == TRIG_ABSTIME);
    assert(g_rf.captured_tx_adv.startTrigger.pastTrig == 1U);
    assert(g_rf.captured_tx_adv.startTime == 3000000U);
    assert(g_rf.captured_tx_adv.pktConf.bFsOff == 0U);
    assert(g_rf.captured_tx_adv.pktConf.bUseCrc == 1U);
    assert(g_rf.captured_tx_adv.numHdrBits == 0U);
    assert(g_rf.captured_tx_adv.pktLen == (uint16_t)(sizeof(bcn) + 1U));
    assert(g_rf.captured_tx_adv.preTrigger.triggerType == TRIG_REL_START);
    assert(g_rf.captured_tx_adv.preTime == ((8U * 4000U) + 1600U));
    assert(g_rf.captured_tx_adv.syncWord == RF_cmdPropTx.syncWord);
    assert(g_rf.captured_tx_adv_bytes[0] == sizeof(bcn));
    assert(memcmp(&g_rf.captured_tx_adv_bytes[1], bcn, sizeof(bcn)) == 0);

    mock_reset_exec_flags();
    assert(rf_slot_local_send_bcn(0U, 0U, false, bcn, 10U, 12U));
    assert(g_rf.captured_tx_adv.startTrigger.triggerType == TRIG_NOW);
    assert(g_rf.captured_tx_adv.preTime == ((12U * 4000U) + 1600U));

    /* W_local 接收与立即应答。 */
    mock_reset_exec_flags();
    assert(rf_slot_local_rx(0U, 3500000U, rx_buf, sizeof(rx_buf), &rx_res) ==
           RF_SLOT_RX_TIMEOUT);
    assert(g_rf.captured_rx.startTrigger.triggerType == TRIG_NOW);
    assert(g_rf.captured_rx.endTrigger.triggerType == TRIG_ABSTIME);
    assert(g_rf.captured_rx.endTime == 3500000U);
    assert(rf_slot_local_tx_now(bcn, 8U));
    assert(g_rf.captured_tx.startTrigger.triggerType == TRIG_NOW);

    /* 参数边界与 NULL 保护。 */
    assert(!rf_slot_local_send_bcn(4U, 0U, false, bcn, 8U, 8U));
    assert(!rf_slot_local_send_bcn(0U, 0U, false, NULL, 8U, 8U));
    assert(!rf_slot_local_send_bcn(0U, 0U, false, bcn, 0U, 8U));
    assert(!rf_slot_local_send_bcn(0U, 0U, false, bcn, 101U, 8U));
    assert(!rf_slot_local_send_bcn(0U, 0U, false, bcn, 8U, 0U));
    assert(!rf_slot_local_send_bcn(0U, 0U, false, bcn, 8U, 201U));
    assert(!rf_slot_local_tx_now(NULL, 8U));
    assert(!rf_slot_local_tx_now(bcn, 0U));
    assert(!rf_slot_local_tx_now(bcn, 101U));
    assert(rf_slot_pipe_tx_ack(4U, 0U, false, bcn, 8U, rx_buf, 8U, &tx_res) ==
           RF_SLOT_TX_ERR);
    assert(tx_res.status == RF_SLOT_TX_ERR);
    assert(rf_slot_pipe_tx_ack(0U, 0U, false, bcn, 0U, rx_buf, 8U, &tx_res) ==
           RF_SLOT_TX_ERR);
    assert(rf_slot_pipe_tx_ack(0U, 0U, false, bcn, 101U, rx_buf, 8U, &tx_res) ==
           RF_SLOT_TX_ERR);
    assert(rf_slot_pipe_rx_data(0U, 0U, NULL, 8U, &rx_res) == RF_SLOT_RX_ERR);
    assert(rf_slot_pipe_rx_data(0U, 0U, rx_buf, 0U, &rx_res) == RF_SLOT_RX_ERR);
    rf_slot_get_stats(NULL);
    mock_assert_baselines_untouched();
}

static void test_group8_fs_loss_and_recovery(void)
{
    uint8_t buf[32];
    uint8_t ack[16];
    rf_slot_tx_result_t tx_res;
    rf_slot_rx_result_t rx_res;
    rf_slot_stats_t stats;

    memset(buf, 0x55, sizeof(buf));
    rf_slot_reset_stats();
    g_rf.inject_rx_on_run = false;
    g_rf.fs_calls = 0U;
    g_rf.yield_calls = 0U;
    g_rf.next_fs_status = DONE_OK;
    g_rf.next_cs_status = PROP_DONE_IDLE;
    g_rf.next_tx_status = PROP_DONE_OK;
    g_rf.next_rx_status = PROP_DONE_RXTIMEOUT;

    /* 1. CMD_FS ERROR_SYNTH_PROG：断电 yield 并允许后续重锁恢复。 */
    g_rf.next_fs_status = ERROR_SYNTH_PROG;
    assert(!rf_slot_prepare(RF_SLOT_PHY_50K, 1U));
    assert(g_rf.yield_calls >= 1U);
    assert(g_rf.last_yield_handle == MOCK_HANDLE_50K);
    g_rf.next_fs_status = DONE_OK;
    assert(rf_slot_prepare(RF_SLOT_PHY_50K, 1U));
    assert(g_rf.fs_calls == 2U);

    /* 2. pipe_tx_ack TX 返回 PROP_ERROR_NO_FS：必须 yield 并在下次重锁。 */
    g_rf.fs_calls = 0U;
    g_rf.yield_calls = 0U;
    g_rf.next_tx_status = PROP_ERROR_NO_FS;
    assert(rf_slot_pipe_tx_ack(1U,
                               100000U,
                               false,
                               buf,
                               10U,
                               ack,
                               sizeof(ack),
                               &tx_res) == RF_SLOT_TX_ERR);
    assert(g_rf.yield_calls == 1U);
    assert(g_rf.last_yield_handle == MOCK_HANDLE_50K);
    g_rf.next_tx_status = PROP_DONE_OK;
    g_rf.next_rx_status = PROP_DONE_RXTIMEOUT;
    assert(rf_slot_pipe_tx_ack(1U,
                               220000U,
                               false,
                               buf,
                               10U,
                               ack,
                               sizeof(ack),
                               &tx_res) == RF_SLOT_TX_NO_ACK);
    assert(g_rf.fs_calls == 1U);

    /* 3. pipe_tx_ack CS 返回 ERROR_NO_FS：不得执行 TX 且须失效频综缓存。 */
    g_rf.fs_calls = 0U;
    g_rf.yield_calls = 0U;
    g_rf.next_cs_status = ERROR_NO_FS;
    mock_reset_exec_flags();
    assert(rf_slot_pipe_tx_ack(1U,
                               340000U,
                               true,
                               buf,
                               10U,
                               ack,
                               sizeof(ack),
                               &tx_res) == RF_SLOT_TX_ERR);
    assert(g_rf.cs_executed);
    assert(!g_rf.tx_executed);
    assert(g_rf.yield_calls == 1U);
    assert(g_rf.last_yield_handle == MOCK_HANDLE_50K);
    assert(rf_slot_prepare(RF_SLOT_PHY_50K, 1U));
    assert(g_rf.fs_calls == 1U);

    /* 4. pipe_rx_data 返回 PROP_ERROR_NO_SETUP：须清除活动 PHY 与锁频缓存。 */
    rf_slot_reset_stats();
    g_rf.fs_calls = 0U;
    g_rf.yield_calls = 0U;
    g_rf.next_rx_status = PROP_ERROR_NO_SETUP;
    assert(rf_slot_pipe_rx_data(1U,
                                460000U,
                                buf,
                                sizeof(buf),
                                &rx_res) == RF_SLOT_RX_ERR);
    assert(g_rf.yield_calls == 1U);
    assert(g_rf.last_yield_handle == MOCK_HANDLE_50K);
    assert(!rf_slot_pipe_tx_ack_reply(ack, 6U, NULL));
    assert(rf_slot_prepare(RF_SLOT_PHY_50K, 1U));
    assert(g_rf.fs_calls == 1U);
    rf_slot_get_stats(&stats);
    assert(stats.phy_switches_50k == 1U);

    /* 5. pipe_tx_ack_reply 返回 PROP_ERROR_NO_FS：必须 yield 并失效缓存。 */
    g_rf.fs_calls = 0U;
    g_rf.yield_calls = 0U;
    g_rf.next_tx_status = PROP_ERROR_NO_FS;
    assert(!rf_slot_pipe_tx_ack_reply(ack, 6U, NULL));
    assert(g_rf.yield_calls == 1U);
    assert(g_rf.last_yield_handle == MOCK_HANDLE_50K);
    g_rf.next_tx_status = PROP_DONE_OK;
    assert(!rf_slot_pipe_tx_ack_reply(ack, 6U, NULL));
    assert(rf_slot_prepare(RF_SLOT_PHY_50K, 1U));
    assert(g_rf.fs_calls == 1U);

    /* 6. local_send_bcn 返回 PROP_ERROR_NO_FS：yield 后下次自动重锁恢复。 */
    g_rf.fs_calls = 0U;
    g_rf.yield_calls = 0U;
    g_rf.next_tx_status = PROP_ERROR_NO_FS;
    assert(!rf_slot_local_send_bcn(1U, 0U, false, buf, 12U, 8U));
    assert(g_rf.yield_calls == 1U);
    assert(g_rf.last_yield_handle == MOCK_HANDLE_50K);
    g_rf.next_tx_status = PROP_DONE_OK;
    assert(rf_slot_local_send_bcn(1U, 0U, false, buf, 12U, 8U));
    assert(g_rf.fs_calls == 1U);

    /* 7. wbyp_tx_ack RX 返回 ERROR_NO_SETUP：yield LRM 并清除活动 PHY。 */
    assert(rf_slot_prepare(RF_SLOT_PHY_LRM, 2U));
    rf_slot_reset_stats();
    g_rf.fs_calls = 0U;
    g_rf.yield_calls = 0U;
    g_rf.next_tx_status = PROP_DONE_OK;
    g_rf.next_rx_status = ERROR_NO_SETUP;
    assert(rf_slot_wbyp_tx_ack(2U,
                               600000U,
                               buf,
                               20U,
                               ack,
                               sizeof(ack),
                               &tx_res) == RF_SLOT_TX_ERR);
    assert(g_rf.yield_calls == 1U);
    assert(g_rf.last_yield_handle == MOCK_HANDLE_LRM);
    assert(!rf_slot_wbyp_tx_ack_reply(ack, 6U, NULL));
    assert(rf_slot_prepare(RF_SLOT_PHY_LRM, 2U));
    assert(g_rf.fs_calls == 1U);
    rf_slot_get_stats(&stats);
    assert(stats.phy_switches_lrm == 1U);
    mock_assert_baselines_untouched();
}

static void test_group9_edge_bounds_and_errors(void)
{
    uint8_t tx_buf[32];
    uint8_t rx_buf[100];
    uint8_t small_rx[16];
    uint8_t valid_pkt[8] = { 1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U };
    uint8_t ack_buf[16];
    rf_slot_tx_result_t tx_res;
    rf_slot_rx_result_t rx_res;
    rf_slot_stats_t stats;
    uint32_t slot_start;

    memset(tx_buf, 0x11, sizeof(tx_buf));
    g_rf.next_fs_status = DONE_OK;
    assert(rf_slot_prepare(RF_SLOT_PHY_50K, 0U));
    rf_slot_reset_stats();

    /* 1. pkt_len > rx_max_len：返回 RX_ERR，队列推进后下次正常接收。 */
    g_rf.next_rx_status = PROP_DONE_OK;
    g_rf.inject_rx_on_run = true;
    g_rf.inject_entry_status = DATA_ENTRY_FINISHED;
    g_rf.inject_pkt_len = 20U;
    memset(g_rf.inject_payload, 0xAA, 20U);
    assert(rf_slot_pipe_rx_data(0U,
                                100000U,
                                small_rx,
                                sizeof(small_rx),
                                &rx_res) == RF_SLOT_RX_ERR);
    assert(rx_res.status == RF_SLOT_RX_ERR);

    /* 2. pkt_len > RF_SLOT_MAX_PAYLOAD (101 B)：同样须推进队列不卡死。 */
    g_rf.inject_pkt_len = 101U;
    memset(g_rf.inject_payload, 0xBB, 101U);
    assert(rf_slot_pipe_rx_data(0U,
                                220000U,
                                rx_buf,
                                sizeof(rx_buf),
                                &rx_res) == RF_SLOT_RX_ERR);
    assert(rx_res.status == RF_SLOT_RX_ERR);

    /* 后续合法帧必须正常提取。 */
    g_rf.inject_pkt_len = 8U;
    memcpy(g_rf.inject_payload, valid_pkt, 8U);
    assert(rf_slot_pipe_rx_data(0U,
                                340000U,
                                rx_buf,
                                sizeof(rx_buf),
                                &rx_res) == RF_SLOT_RX_OK);
    assert(rx_res.rx_len == 8U);
    assert(memcmp(rx_buf, valid_pkt, 8U) == 0);

    /* 3. 时隙超时 overrun：tail_margin_ticks 为负并刷新最小值。 */
    slot_start = 500000U;
    g_rf.mock_rat_time = slot_start + RF_SLOT_MICROSLOT_TICKS + 2500U;
    g_rf.tx_dt_ticks = 0U;
    g_rf.rx_dt_ticks = 0U;
    g_rf.next_tx_status = PROP_DONE_OK;
    g_rf.next_rx_status = PROP_DONE_OK;
    assert(rf_slot_pipe_tx_ack(0U,
                               slot_start,
                               false,
                               tx_buf,
                               16U,
                               ack_buf,
                               sizeof(ack_buf),
                               &tx_res) == RF_SLOT_TX_ACK_OK);
    assert(tx_res.tail_margin_ticks == -2500);

    /* 4. CMD_PROP_CS 非 IDLE/BUSY 错误：返回 TX_ERR，不计入 LBT_BUSY。 */
    g_rf.next_cs_status = PROP_ERROR_PAR;
    mock_reset_exec_flags();
    assert(rf_slot_pipe_tx_ack(0U,
                               700000U,
                               true,
                               tx_buf,
                               16U,
                               ack_buf,
                               sizeof(ack_buf),
                               &tx_res) == RF_SLOT_TX_ERR);
    assert(g_rf.cs_executed);
    assert(!g_rf.tx_executed);

    /* 5. local_send_bcn 非 PROP_DONE_OK（非 FS 错误）：返回 false 且不 yield。 */
    g_rf.yield_calls = 0U;
    g_rf.next_tx_status = PROP_ERROR_TXUNF;
    assert(!rf_slot_local_send_bcn(0U, 0U, false, tx_buf, 12U, 8U));
    assert(g_rf.yield_calls == 0U);

    /* 6. wbyp_tx_ack ACK 超时：统计 wbyp_tx_no_ack 且不污染 max_wbyp_rtt。 */
    g_rf.inject_rx_on_run = false;
    g_rf.mock_rat_time = 1000000U;
    g_rf.tx_dt_ticks = 300000U;
    g_rf.rx_dt_ticks = 180000U;
    g_rf.next_tx_status = PROP_DONE_OK;
    g_rf.next_rx_status = PROP_DONE_RXTIMEOUT;
    assert(rf_slot_wbyp_tx_ack(2U,
                               1000000U,
                               tx_buf,
                               20U,
                               ack_buf,
                               sizeof(ack_buf),
                               &tx_res) == RF_SLOT_TX_NO_ACK);
    assert(tx_res.status == RF_SLOT_TX_NO_ACK);

    /* 7. wbyp_tx_ack 启动前失败（done_rat < wbyp_start_rat）：RTT 钳为 0。 */
    g_rf.mock_rat_time = 2000000U - 500U;
    g_rf.fs_dt_ticks = 0U;
    g_rf.tx_dt_ticks = 0U;
    g_rf.next_tx_status = PROP_ERROR_PAR;
    assert(rf_slot_wbyp_tx_ack(2U,
                               2000000U,
                               tx_buf,
                               20U,
                               ack_buf,
                               sizeof(ack_buf),
                               &tx_res) == RF_SLOT_TX_ERR);
    assert(tx_res.wbyp_rtt_ticks == 0U);

    rf_slot_get_stats(&stats);
    assert(stats.slot_rx_ok == 1U);
    assert(stats.slot_tx_ok == 1U);
    assert(stats.min_50k_tail_margin_ticks == -2500);
    assert(stats.slot_tx_lbt_busy == 0U);
    assert(stats.wbyp_tx_no_ack == 1U);
    assert(stats.max_wbyp_rtt_ticks == 0U);
    assert(stats.rf_errors == 5U);
    mock_assert_baselines_untouched();
}

int main(void)
{
    test_group1_init_and_rollback();
    test_group2_prepare_phy_switching();
    test_group3_pipe_tx_ack_standard();
    test_group4_pipe_tx_ack_s1_lbt();
    test_group5_pipe_rx_and_ack_reply();
    test_group6_wbyp_lrm_tx_rx();
    test_group7_local_helpers_and_guards();
    test_group8_fs_loss_and_recovery();
    test_group9_edge_bounds_and_errors();
    printf("rf_slot_engine_test: all 9 groups PASSED\n");
    return 0;
}
