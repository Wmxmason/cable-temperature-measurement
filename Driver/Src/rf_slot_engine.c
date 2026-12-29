#include <limits.h>
#include <stddef.h>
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

#define RF_SLOT_NUM_DATA_ENTRIES        2U                                     /* 静态双缓冲接收队列项数 */
/* 附加字节：1B 长度头 + 1B RSSI + 4B RAT 时间戳 + 1B 状态（bIncludeCrc = 0）。 */
#define RF_SLOT_NUM_APPENDED_BYTES      7U                                     /* 每接收项附加 metadata */
#define RF_SLOT_TX_ADV_STARTUP_TICKS    1600U                                  /* TX_ADV 0.40 ms 启动补偿 */

typedef struct
{
    uint16_t frequency;
    uint16_t fract_freq;
} rf_slot_channel_t;

static const rf_slot_channel_t s_channels[RF_SLOT_CHANNEL_COUNT] = {
    { .frequency = 433U, .fract_freq = 0x3333U },                              /* ch 0: 433.20 MHz */
    { .frequency = 433U, .fract_freq = 0x999AU },                              /* ch 1: 433.60 MHz */
    { .frequency = 434U, .fract_freq = 0x0000U },                              /* ch 2: 434.00 MHz */
    { .frequency = 434U, .fract_freq = 0x6666U }                               /* ch 3: 434.40 MHz */
};

static RF_Object s_rf_obj_50k;
static RF_Object s_rf_obj_lrm;
static RF_Handle s_rf_hnd_50k;
static RF_Handle s_rf_hnd_lrm;
static dataQueue_t s_rx_queue;
static rfc_propRxOutput_t s_rx_output;

/* 私有射频命令副本，避免污染 SmartRF 全局基线结构体。 */
static rfc_CMD_FS_t s_cmd_fs;
static rfc_CMD_PROP_CS_t s_cmd_cs;
static rfc_CMD_PROP_TX_t s_cmd_tx;
static rfc_CMD_PROP_TX_ADV_t s_cmd_tx_adv;
static rfc_CMD_PROP_RX_t s_cmd_rx;
static uint8_t s_tx_adv_buf[RF_SLOT_MAX_PAYLOAD + 1U];

static bool s_initialized;
static bool s_has_active_phy;
static bool s_fs_locked;
static rf_slot_phy_t s_active_phy;
static uint8_t s_active_ch;
static rf_slot_stats_t s_stats;

/* RF Core 要求接收数据项缓冲区按 4 字节对齐。 */
#if defined(__TI_COMPILER_VERSION__)
#pragma DATA_ALIGN(s_rx_entry_buf, 4);
static uint8_t s_rx_entry_buf[RF_QUEUE_DATA_ENTRY_BUFFER_SIZE(RF_SLOT_NUM_DATA_ENTRIES,
                                                              RF_SLOT_MAX_PAYLOAD,
                                                              RF_SLOT_NUM_APPENDED_BYTES)];
#elif defined(__IAR_SYSTEMS_ICC__)
#pragma data_alignment = 4
static uint8_t s_rx_entry_buf[RF_QUEUE_DATA_ENTRY_BUFFER_SIZE(RF_SLOT_NUM_DATA_ENTRIES,
                                                              RF_SLOT_MAX_PAYLOAD,
                                                              RF_SLOT_NUM_APPENDED_BYTES)];
#elif defined(__GNUC__)
static uint8_t s_rx_entry_buf[RF_QUEUE_DATA_ENTRY_BUFFER_SIZE(RF_SLOT_NUM_DATA_ENTRIES,
                                                              RF_SLOT_MAX_PAYLOAD,
                                                              RF_SLOT_NUM_APPENDED_BYTES)]
    __attribute__((aligned(4)));
#else
#error "Unsupported compiler"
#endif

static uint32_t rf_slot_read_u32_le(const uint8_t *src)
{
    return ((uint32_t)src[0]) |
           ((uint32_t)src[1] << 8U) |
           ((uint32_t)src[2] << 16U) |
           ((uint32_t)src[3] << 24U);
}

static RF_Handle rf_slot_get_handle(rf_slot_phy_t phy)
{
    return (phy == RF_SLOT_PHY_LRM) ? s_rf_hnd_lrm : s_rf_hnd_50k;
}

static void rf_slot_handle_fs_loss(rf_slot_phy_t phy,
                                   uint16_t status)
{
    if (status == PROP_ERROR_NO_FS ||
        status == ERROR_NO_FS ||
        status == PROP_ERROR_NO_SETUP ||
        status == ERROR_NO_SETUP ||
        status == ERROR_SYNTH_PROG)
    {
        /* 按 TI PG2.1 勘误恢复要求断电重启射频核并失效频综缓存。 */
        RF_yield(rf_slot_get_handle(phy));
        s_fs_locked = false;
        if (status == PROP_ERROR_NO_SETUP || status == ERROR_NO_SETUP)
        {
            s_has_active_phy = false;
        }
    }
}

static void rf_slot_drain_finished_entries(void)
{
    uint8_t i;
    rfc_dataEntryGeneral_t *entry;

    for (i = 0U; i < RF_SLOT_NUM_DATA_ENTRIES; i++)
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

static rf_slot_rx_status_t rf_slot_extract_rx_entry(uint8_t *buf,
                                                    uint8_t max_len,
                                                    uint8_t *rx_len,
                                                    int8_t *rssi_dbm,
                                                    uint32_t *sfd_rat)
{
    rfc_dataEntryGeneral_t *entry;
    const uint8_t *data;
    uint8_t pkt_len;

    entry = RFQueue_getDataEntry();
    if (entry == NULL || entry->status != DATA_ENTRY_FINISHED)
    {
        return RF_SLOT_RX_ERR;
    }

    data = (const uint8_t *)&entry->data;
    pkt_len = data[0];
    if (pkt_len > RF_SLOT_MAX_PAYLOAD || pkt_len > max_len)
    {
        (void)RFQueue_nextEntry();
        return RF_SLOT_RX_ERR;
    }

    if (pkt_len > 0U)
    {
        memcpy(buf,
               &data[1],
               pkt_len);
    }

    if (rx_len != NULL)
    {
        *rx_len = pkt_len;
    }

    if (rssi_dbm != NULL)
    {
        *rssi_dbm = (int8_t)data[1U + pkt_len];
    }

    if (sfd_rat != NULL)
    {
        *sfd_rat = rf_slot_read_u32_le(&data[2U + pkt_len]);
    }

    (void)RFQueue_nextEntry();
    return RF_SLOT_RX_OK;
}

static rf_slot_rx_status_t rf_slot_finish_rx_cmd(uint16_t status,
                                                 uint8_t *buf,
                                                 uint8_t max_len,
                                                 uint8_t *rx_len,
                                                 int8_t *rssi_dbm,
                                                 uint32_t *sfd_rat)
{
    rfc_dataEntryGeneral_t *entry;

    if (status == PROP_DONE_OK)
    {
        return rf_slot_extract_rx_entry(buf,
                                        max_len,
                                        rx_len,
                                        rssi_dbm,
                                        sfd_rat);
    }

    if (status == PROP_DONE_ENDED)
    {
        entry = RFQueue_getDataEntry();
        if (entry != NULL && entry->status == DATA_ENTRY_FINISHED)
        {
            return rf_slot_extract_rx_entry(buf,
                                            max_len,
                                            rx_len,
                                            rssi_dbm,
                                            sfd_rat);
        }

        rf_slot_drain_finished_entries();
        return RF_SLOT_RX_TIMEOUT;
    }

    if (status == PROP_DONE_RXTIMEOUT)
    {
        rf_slot_drain_finished_entries();
        return RF_SLOT_RX_TIMEOUT;
    }

    rf_slot_drain_finished_entries();
    return RF_SLOT_RX_ERR;
}

static void rf_slot_setup_tx_cmd(rf_slot_phy_t phy,
                                 const uint8_t *payload,
                                 uint8_t len)
{
    const rfc_CMD_PROP_TX_t *base;

    base = (phy == RF_SLOT_PHY_LRM) ? &RF_cmdPropTx_sl_lr : &RF_cmdPropTx;
    memcpy(&s_cmd_tx,
           base,
           sizeof(s_cmd_tx));

    s_cmd_tx.commandNo = CMD_PROP_TX;
    s_cmd_tx.status = 0U;
    s_cmd_tx.pNextOp = NULL;
    s_cmd_tx.condition.rule = COND_NEVER;
    s_cmd_tx.condition.nSkip = 0U;
    s_cmd_tx.pktConf.bFsOff = 0U;
    s_cmd_tx.pktLen = len;
    s_cmd_tx.pPkt = (uint8_t *)payload;
}

static void rf_slot_setup_rx_cmd(rf_slot_phy_t phy)
{
    const rfc_CMD_PROP_RX_t *base;

    base = (phy == RF_SLOT_PHY_LRM) ? &RF_cmdPropRx_sl_lr : &RF_cmdPropRx;
    memcpy(&s_cmd_rx,
           base,
           sizeof(s_cmd_rx));

    s_cmd_rx.commandNo = CMD_PROP_RX;
    s_cmd_rx.status = 0U;
    s_cmd_rx.pNextOp = NULL;
    s_cmd_rx.condition.rule = COND_NEVER;
    s_cmd_rx.condition.nSkip = 0U;
    s_cmd_rx.pktConf.bFsOff = 0U;
    s_cmd_rx.pktConf.bRepeatOk = 0U;
    s_cmd_rx.pktConf.bRepeatNok = 1U;
    s_cmd_rx.rxConf.bAutoFlushIgnored = 1U;
    s_cmd_rx.rxConf.bAutoFlushCrcErr = 1U;
    s_cmd_rx.rxConf.bIncludeHdr = 1U;
    s_cmd_rx.rxConf.bIncludeCrc = 0U;
    s_cmd_rx.rxConf.bAppendRssi = 1U;
    s_cmd_rx.rxConf.bAppendTimestamp = 1U;
    s_cmd_rx.rxConf.bAppendStatus = 1U;
    s_cmd_rx.maxPktLen = RF_SLOT_MAX_PAYLOAD;
    s_cmd_rx.pQueue = &s_rx_queue;
    s_cmd_rx.pOutput = (uint8_t *)&s_rx_output;
}

static void rf_slot_setup_s1_cs_cmd(uint32_t slot_start_rat)
{
    memset(&s_cmd_cs,
           0,
           sizeof(s_cmd_cs));

    s_cmd_cs.commandNo = CMD_PROP_CS;
    s_cmd_cs.status = 0U;
    s_cmd_cs.pNextOp = (rfc_radioOp_t *)&s_cmd_tx;
    s_cmd_cs.startTime = slot_start_rat + RF_SLOT_S1_LBT_START_TICKS;
    s_cmd_cs.startTrigger.triggerType = TRIG_ABSTIME;
    s_cmd_cs.startTrigger.pastTrig = 1U;
    s_cmd_cs.condition.rule = COND_STOP_ON_TRUE;
    s_cmd_cs.condition.nSkip = 0U;
    s_cmd_cs.csFsConf.bFsOffIdle = 0U;
    s_cmd_cs.csFsConf.bFsOffBusy = 0U;
    s_cmd_cs.csConf.bEnaRssi = 1U;
    s_cmd_cs.csConf.bEnaCorr = 0U;
    s_cmd_cs.csConf.operation = 0U;
    s_cmd_cs.csConf.busyOp = 1U;
    s_cmd_cs.csConf.idleOp = 0U;
    s_cmd_cs.csConf.timeoutRes = 1U;
    s_cmd_cs.rssiThr = RF_SLOT_S1_LBT_RSSI_THR;
    s_cmd_cs.numRssiIdle = RF_SLOT_S1_LBT_NUM_IDLE;
    s_cmd_cs.numRssiBusy = RF_SLOT_S1_LBT_NUM_BUSY;
    s_cmd_cs.corrPeriod = 0U;
    s_cmd_cs.corrConfig.numCorrInv = 0U;
    s_cmd_cs.corrConfig.numCorrBusy = 0U;
    s_cmd_cs.csEndTrigger.triggerType = TRIG_REL_START;
    s_cmd_cs.csEndTrigger.pastTrig = 1U;
    s_cmd_cs.csEndTime = RF_SLOT_S1_LBT_DUR_TICKS;
}

static rf_slot_tx_status_t rf_slot_run_tx_ack(rf_slot_phy_t phy,
                                              uint8_t ch,
                                              uint32_t slot_start_rat,
                                              uint32_t slot_len_ticks,
                                              uint32_t tx_offset_ticks,
                                              uint32_t ack_timeout_ticks,
                                              bool use_s1_lbt,
                                              const uint8_t *tx_payload,
                                              uint8_t tx_len,
                                              uint8_t *ack_buf,
                                              uint8_t ack_max_len,
                                              rf_slot_tx_result_t *res)
{
    RF_Op *head;
    uint32_t done_rat;
    uint32_t slot_end_rat;
    int32_t tail_margin;
    uint32_t wbyp_rtt;
    uint16_t cs_status;
    uint16_t tx_status;
    uint16_t rx_status;
    uint8_t ack_len;
    int8_t ack_rssi;
    uint32_t ack_sfd;
    rf_slot_rx_status_t rx_res;
    rf_slot_tx_status_t final_status;

    if (res != NULL)
    {
        memset(res,
               0,
               sizeof(*res));
        res->status = RF_SLOT_TX_ERR;
    }

    if (!s_initialized || ch >= RF_SLOT_CHANNEL_COUNT ||
        tx_payload == NULL || tx_len == 0U || tx_len > RF_SLOT_MAX_PAYLOAD ||
        ack_buf == NULL || ack_max_len == 0U)
    {
        return RF_SLOT_TX_ERR;
    }

    if (!rf_slot_prepare(phy, ch))
    {
        return RF_SLOT_TX_ERR;
    }

    rf_slot_drain_finished_entries();
    memset(&s_rx_output,
           0,
           sizeof(s_rx_output));

    rf_slot_setup_tx_cmd(phy,
                         tx_payload,
                         tx_len);
    rf_slot_setup_rx_cmd(phy);

    s_cmd_tx.pNextOp = (rfc_radioOp_t *)&s_cmd_rx;
    s_cmd_tx.condition.rule = COND_STOP_ON_FALSE;
    s_cmd_tx.pktConf.bFsOff = 0U;

    s_cmd_rx.startTrigger.triggerType = TRIG_REL_PREVEND;
    s_cmd_rx.startTrigger.pastTrig = 1U;
    s_cmd_rx.startTime = 0U;
    s_cmd_rx.endTrigger.triggerType = TRIG_REL_START;
    s_cmd_rx.endTrigger.pastTrig = 1U;
    s_cmd_rx.endTime = ack_timeout_ticks;
    s_cmd_rx.pktConf.bFsOff = 0U;

    if (use_s1_lbt)
    {
        rf_slot_setup_s1_cs_cmd(slot_start_rat);
        s_cmd_tx.startTrigger.triggerType = TRIG_NOW;
        s_cmd_tx.startTrigger.pastTrig = 0U;
        s_cmd_tx.startTime = 0U;
        head = (RF_Op *)&s_cmd_cs;
    }
    else
    {
        s_cmd_cs.status = 0U;
        s_cmd_tx.startTrigger.triggerType = TRIG_ABSTIME;
        s_cmd_tx.startTrigger.pastTrig = 1U;
        s_cmd_tx.startTime = slot_start_rat + tx_offset_ticks;
        head = (RF_Op *)&s_cmd_tx;
    }

    (void)RF_runCmd(rf_slot_get_handle(phy),
                    head,
                    RF_PriorityNormal,
                    NULL,
                    0U);

    /* 退出前立即清除链式指针，避免残留交叉引用。 */
    s_cmd_cs.pNextOp = NULL;
    s_cmd_cs.condition.rule = COND_NEVER;
    s_cmd_tx.pNextOp = NULL;
    s_cmd_tx.condition.rule = COND_NEVER;

    done_rat = RF_getCurrentTime();
    slot_end_rat = slot_start_rat + slot_len_ticks;
    tail_margin = TIME_DIFF(slot_end_rat, done_rat);
    wbyp_rtt = (phy == RF_SLOT_PHY_LRM &&
                TIME_AFTER_EQ(done_rat, slot_start_rat)) ?
               TIME_ELAPSED(done_rat, slot_start_rat) : 0U;

    cs_status = use_s1_lbt ? s_cmd_cs.status : 0U;
    tx_status = s_cmd_tx.status;
    rx_status = s_cmd_rx.status;

    ack_len = 0U;
    ack_rssi = 0;
    ack_sfd = 0U;
    final_status = RF_SLOT_TX_ERR;

    if (use_s1_lbt &&
        (cs_status == PROP_DONE_BUSY || cs_status == PROP_DONE_BUSYTIMEOUT))
    {
        rf_slot_drain_finished_entries();
        s_stats.slot_tx_lbt_busy++;
        final_status = RF_SLOT_TX_LBT_BUSY;
    }
    else if (use_s1_lbt &&
             cs_status != PROP_DONE_IDLE &&
             cs_status != PROP_DONE_IDLETIMEOUT)
    {
        rf_slot_drain_finished_entries();
        rf_slot_handle_fs_loss(phy,
                               cs_status);
        s_stats.rf_errors++;
        final_status = RF_SLOT_TX_ERR;
    }
    else if (tx_status != PROP_DONE_OK)
    {
        rf_slot_drain_finished_entries();
        rf_slot_handle_fs_loss(phy,
                               tx_status);
        s_stats.rf_errors++;
        final_status = RF_SLOT_TX_ERR;
    }
    else
    {
        rx_res = rf_slot_finish_rx_cmd(rx_status,
                                       ack_buf,
                                       ack_max_len,
                                       &ack_len,
                                       &ack_rssi,
                                       &ack_sfd);
        if (rx_res == RF_SLOT_RX_OK)
        {
            if (phy == RF_SLOT_PHY_50K)
            {
                s_stats.slot_tx_ok++;
                if (tail_margin < s_stats.min_50k_tail_margin_ticks)
                {
                    s_stats.min_50k_tail_margin_ticks = tail_margin;
                }
            }
            else
            {
                s_stats.wbyp_tx_ok++;
                if (wbyp_rtt > s_stats.max_wbyp_rtt_ticks)
                {
                    s_stats.max_wbyp_rtt_ticks = wbyp_rtt;
                }
            }
            final_status = RF_SLOT_TX_ACK_OK;
        }
        else if (rx_res == RF_SLOT_RX_TIMEOUT)
        {
            if (phy == RF_SLOT_PHY_50K)
            {
                s_stats.slot_tx_no_ack++;
            }
            else
            {
                s_stats.wbyp_tx_no_ack++;
            }
            final_status = RF_SLOT_TX_NO_ACK;
        }
        else
        {
            rf_slot_handle_fs_loss(phy,
                                   rx_status);
            s_stats.rf_errors++;
            final_status = RF_SLOT_TX_ERR;
        }
    }

    if (res != NULL)
    {
        res->status = final_status;
        res->ack_len = ack_len;
        res->ack_rssi_dbm = ack_rssi;
        res->ack_sfd_rat = ack_sfd;
        res->slot_done_rat = done_rat;
        res->tail_margin_ticks = tail_margin;
        res->wbyp_rtt_ticks = wbyp_rtt;
        res->lbt_cs_status = cs_status;
        res->tx_cmd_status = tx_status;
        res->rx_cmd_status = rx_status;
    }

    return final_status;
}

static rf_slot_rx_status_t rf_slot_run_rx_window(rf_slot_phy_t phy,
                                                 uint8_t ch,
                                                 uint32_t start_rat,
                                                 bool use_start_abstime,
                                                 uint32_t end_rat,
                                                 uint8_t *rx_buf,
                                                 uint8_t rx_max_len,
                                                 rf_slot_rx_result_t *res)
{
    uint32_t done_rat;
    uint16_t rx_status;
    uint8_t rx_len;
    int8_t rx_rssi;
    uint32_t rx_sfd;
    rf_slot_rx_status_t status;

    if (res != NULL)
    {
        memset(res,
               0,
               sizeof(*res));
        res->status = RF_SLOT_RX_ERR;
    }

    if (!s_initialized || ch >= RF_SLOT_CHANNEL_COUNT ||
        rx_buf == NULL || rx_max_len == 0U)
    {
        return RF_SLOT_RX_ERR;
    }

    if (!rf_slot_prepare(phy, ch))
    {
        return RF_SLOT_RX_ERR;
    }

    rf_slot_drain_finished_entries();
    memset(&s_rx_output,
           0,
           sizeof(s_rx_output));

    rf_slot_setup_rx_cmd(phy);
    if (use_start_abstime)
    {
        s_cmd_rx.startTrigger.triggerType = TRIG_ABSTIME;
        s_cmd_rx.startTrigger.pastTrig = 1U;
        s_cmd_rx.startTime = start_rat;
    }
    else
    {
        s_cmd_rx.startTrigger.triggerType = TRIG_NOW;
        s_cmd_rx.startTrigger.pastTrig = 0U;
        s_cmd_rx.startTime = 0U;
    }

    s_cmd_rx.endTrigger.triggerType = TRIG_ABSTIME;
    s_cmd_rx.endTrigger.pastTrig = 1U;
    s_cmd_rx.endTime = end_rat;

    (void)RF_runCmd(rf_slot_get_handle(phy),
                    (RF_Op *)&s_cmd_rx,
                    RF_PriorityNormal,
                    NULL,
                    0U);

    done_rat = RF_getCurrentTime();
    rx_status = s_cmd_rx.status;
    rx_len = 0U;
    rx_rssi = 0;
    rx_sfd = 0U;

    status = rf_slot_finish_rx_cmd(rx_status,
                                   rx_buf,
                                   rx_max_len,
                                   &rx_len,
                                   &rx_rssi,
                                   &rx_sfd);
    if (status == RF_SLOT_RX_OK)
    {
        s_stats.slot_rx_ok++;
    }
    else if (status == RF_SLOT_RX_TIMEOUT)
    {
        s_stats.slot_rx_timeout++;
    }
    else
    {
        rf_slot_handle_fs_loss(phy,
                               rx_status);
        s_stats.rf_errors++;
    }

    if (res != NULL)
    {
        res->status = status;
        res->rx_len = rx_len;
        res->rx_rssi_dbm = rx_rssi;
        res->rx_sfd_rat = rx_sfd;
        res->rx_done_rat = done_rat;
        res->rx_cmd_status = rx_status;
    }

    return status;
}

static bool rf_slot_tx_now_checked(rf_slot_phy_t expected_phy,
                                   const uint8_t *payload,
                                   uint8_t len,
                                   uint32_t *tx_done_rat)
{
    if (!s_initialized || !s_has_active_phy || !s_fs_locked ||
        s_active_phy != expected_phy || payload == NULL ||
        len == 0U || len > RF_SLOT_MAX_PAYLOAD)
    {
        return false;
    }

    rf_slot_setup_tx_cmd(expected_phy,
                         payload,
                         len);
    s_cmd_tx.startTrigger.triggerType = TRIG_NOW;
    s_cmd_tx.startTrigger.pastTrig = 0U;
    s_cmd_tx.startTime = 0U;
    s_cmd_tx.pktConf.bFsOff = 0U;

    (void)RF_runCmd(rf_slot_get_handle(expected_phy),
                    (RF_Op *)&s_cmd_tx,
                    RF_PriorityNormal,
                    NULL,
                    0U);

    if (tx_done_rat != NULL)
    {
        *tx_done_rat = RF_getCurrentTime();
    }

    if (s_cmd_tx.status != PROP_DONE_OK)
    {
        rf_slot_handle_fs_loss(expected_phy,
                               s_cmd_tx.status);
        s_stats.rf_errors++;
        return false;
    }

    return true;
}

bool rf_slot_init(void)
{
    RF_Params rf_params;
    RF_Handle hnd_50k;
    RF_Handle hnd_lrm;

    if (s_initialized)
    {
        return true;
    }

    if (RFQueue_defineQueue(&s_rx_queue,
                            s_rx_entry_buf,
                            (uint16_t)sizeof(s_rx_entry_buf),
                            RF_SLOT_NUM_DATA_ENTRIES,
                            RF_SLOT_MAX_PAYLOAD + RF_SLOT_NUM_APPENDED_BYTES) != 0U)
    {
        return false;
    }

    memset(&s_rx_output,
           0,
           sizeof(s_rx_output));
    rf_slot_reset_stats();

    RF_Params_init(&rf_params);
    hnd_50k = RF_open(&s_rf_obj_50k,
                      &RF_prop,
                      (RF_RadioSetup *)&RF_cmdPropRadioDivSetup,
                      &rf_params);
    if (hnd_50k == NULL)
    {
        return false;
    }

    RF_Params_init(&rf_params);
    hnd_lrm = RF_open(&s_rf_obj_lrm,
                      &RF_prop_sl_lr,
                      (RF_RadioSetup *)&RF_cmdPropRadioDivSetup_sl_lr,
                      &rf_params);
    if (hnd_lrm == NULL)
    {
        RF_close(hnd_50k);
        return false;
    }

    s_rf_hnd_50k = hnd_50k;
    s_rf_hnd_lrm = hnd_lrm;
    s_has_active_phy = false;
    s_fs_locked = false;
    s_active_phy = RF_SLOT_PHY_50K;
    s_active_ch = 0U;
    s_initialized = true;
    return true;
}

bool rf_slot_is_initialized(void)
{
    return s_initialized;
}

void rf_slot_yield(void)
{
    RF_Handle target;

    if (!s_initialized)
    {
        return;
    }

    target = s_has_active_phy ? rf_slot_get_handle(s_active_phy) : s_rf_hnd_50k;
    RF_yield(target);
    s_fs_locked = false;
}

uint32_t rf_slot_get_rat_time(void)
{
    return RF_getCurrentTime();
}

rf_slot_phy_t rf_slot_active_phy(void)
{
    return s_active_phy;
}

bool rf_slot_prepare(rf_slot_phy_t phy,
                     uint8_t ch)
{
    const rfc_CMD_FS_t *fs_base;
    bool is_switch;
    uint32_t t0;
    uint32_t dt;

    if (!s_initialized || ch >= RF_SLOT_CHANNEL_COUNT ||
        (phy != RF_SLOT_PHY_50K && phy != RF_SLOT_PHY_LRM))
    {
        return false;
    }

    if (s_has_active_phy && s_fs_locked &&
        s_active_phy == phy && s_active_ch == ch)
    {
        return true;
    }

    is_switch = (!s_has_active_phy || s_active_phy != phy);
    t0 = is_switch ? RF_getCurrentTime() : 0U;

    if (s_has_active_phy && s_active_phy != phy)
    {
        RF_yield(rf_slot_get_handle(s_active_phy));
        s_fs_locked = false;
    }

    fs_base = (phy == RF_SLOT_PHY_LRM) ? &RF_cmdFs_sl_lr : &RF_cmdFs;
    memcpy(&s_cmd_fs,
           fs_base,
           sizeof(s_cmd_fs));

    s_cmd_fs.commandNo = CMD_FS;
    s_cmd_fs.status = 0U;
    s_cmd_fs.pNextOp = NULL;
    s_cmd_fs.condition.rule = COND_NEVER;
    s_cmd_fs.condition.nSkip = 0U;
    s_cmd_fs.startTrigger.triggerType = TRIG_NOW;
    s_cmd_fs.startTrigger.pastTrig = 0U;
    s_cmd_fs.frequency = s_channels[ch].frequency;
    s_cmd_fs.fractFreq = s_channels[ch].fract_freq;

    (void)RF_runCmd(rf_slot_get_handle(phy),
                    (RF_Op *)&s_cmd_fs,
                    RF_PriorityNormal,
                    NULL,
                    0U);

    if (s_cmd_fs.status != DONE_OK)
    {
        RF_yield(rf_slot_get_handle(phy));
        s_fs_locked = false;
        s_has_active_phy = false;
        s_stats.rf_errors++;
        return false;
    }

    if (is_switch)
    {
        dt = TIME_ELAPSED(RF_getCurrentTime(), t0);
        s_stats.last_phy_switch_ticks = dt;
        if (dt > s_stats.max_phy_switch_ticks)
        {
            s_stats.max_phy_switch_ticks = dt;
        }
        if (phy == RF_SLOT_PHY_50K)
        {
            s_stats.phy_switches_50k++;
        }
        else
        {
            s_stats.phy_switches_lrm++;
        }
    }

    s_active_phy = phy;
    s_active_ch = ch;
    s_has_active_phy = true;
    s_fs_locked = true;
    return true;
}

rf_slot_tx_status_t rf_slot_pipe_tx_ack(uint8_t ch,
                                        uint32_t slot_start_rat,
                                        bool use_s1_lbt,
                                        const uint8_t *tx_payload,
                                        uint8_t tx_len,
                                        uint8_t *ack_buf,
                                        uint8_t ack_max_len,
                                        rf_slot_tx_result_t *res)
{
    return rf_slot_run_tx_ack(RF_SLOT_PHY_50K,
                              ch,
                              slot_start_rat,
                              RF_SLOT_MICROSLOT_TICKS,
                              RF_SLOT_PRE_GUARD_TICKS,
                              RF_SLOT_ACK_RX_TIMEOUT_TICKS,
                              use_s1_lbt,
                              tx_payload,
                              tx_len,
                              ack_buf,
                              ack_max_len,
                              res);
}

rf_slot_rx_status_t rf_slot_pipe_rx_data(uint8_t ch,
                                         uint32_t slot_start_rat,
                                         uint8_t *rx_buf,
                                         uint8_t rx_max_len,
                                         rf_slot_rx_result_t *res)
{
    return rf_slot_run_rx_window(RF_SLOT_PHY_50K,
                                 ch,
                                 slot_start_rat + RF_SLOT_RX_OPEN_TICKS,
                                 true,
                                 slot_start_rat + RF_SLOT_DATA_RX_END_TICKS,
                                 rx_buf,
                                 rx_max_len,
                                 res);
}

bool rf_slot_pipe_tx_ack_reply(const uint8_t *ack_payload,
                               uint8_t ack_len,
                               uint32_t *tx_done_rat)
{
    return rf_slot_tx_now_checked(RF_SLOT_PHY_50K,
                                 ack_payload,
                                 ack_len,
                                 tx_done_rat);
}

rf_slot_tx_status_t rf_slot_wbyp_tx_ack(uint8_t ch,
                                        uint32_t wbyp_start_rat,
                                        const uint8_t *tx_payload,
                                        uint8_t tx_len,
                                        uint8_t *ack_buf,
                                        uint8_t ack_max_len,
                                        rf_slot_tx_result_t *res)
{
    return rf_slot_run_tx_ack(RF_SLOT_PHY_LRM,
                              ch,
                              wbyp_start_rat,
                              RF_SLOT_WBYP_TICKS,
                              RF_SLOT_WBYP_TX_OFFSET_TICKS,
                              RF_SLOT_WBYP_ACK_TIMEOUT_TICKS,
                              false,
                              tx_payload,
                              tx_len,
                              ack_buf,
                              ack_max_len,
                              res);
}

rf_slot_rx_status_t rf_slot_wbyp_rx_data(uint8_t ch,
                                         uint32_t wbyp_start_rat,
                                         uint8_t *rx_buf,
                                         uint8_t rx_max_len,
                                         rf_slot_rx_result_t *res)
{
    return rf_slot_run_rx_window(RF_SLOT_PHY_LRM,
                                 ch,
                                 wbyp_start_rat + RF_SLOT_WBYP_RX_OPEN_TICKS,
                                 true,
                                 wbyp_start_rat + RF_SLOT_WBYP_DATA_RX_END_TICKS,
                                 rx_buf,
                                 rx_max_len,
                                 res);
}

bool rf_slot_wbyp_tx_ack_reply(const uint8_t *ack_payload,
                               uint8_t ack_len,
                               uint32_t *tx_done_rat)
{
    return rf_slot_tx_now_checked(RF_SLOT_PHY_LRM,
                                 ack_payload,
                                 ack_len,
                                 tx_done_rat);
}

bool rf_slot_local_send_bcn(uint8_t ch,
                            uint32_t start_rat,
                            bool use_abstime,
                            const uint8_t *payload,
                            uint8_t len,
                            uint16_t preamble_ms)
{
    if (!s_initialized || ch >= RF_SLOT_CHANNEL_COUNT ||
        payload == NULL || len == 0U || len > RF_SLOT_MAX_PAYLOAD ||
        preamble_ms == 0U || preamble_ms > RF_SLOT_MAX_PREAMBLE_MS)
    {
        return false;
    }

    if (!rf_slot_prepare(RF_SLOT_PHY_50K, ch))
    {
        return false;
    }

    memset(&s_cmd_tx_adv,
           0,
           sizeof(s_cmd_tx_adv));
    s_cmd_tx_adv.commandNo = CMD_PROP_TX_ADV;
    s_cmd_tx_adv.status = 0U;
    s_cmd_tx_adv.pNextOp = NULL;
    s_cmd_tx_adv.condition.rule = COND_NEVER;
    s_cmd_tx_adv.condition.nSkip = 0U;
    if (use_abstime)
    {
        s_cmd_tx_adv.startTrigger.triggerType = TRIG_ABSTIME;
        s_cmd_tx_adv.startTrigger.pastTrig = 1U;
        s_cmd_tx_adv.startTime = start_rat;
    }
    else
    {
        s_cmd_tx_adv.startTrigger.triggerType = TRIG_NOW;
        s_cmd_tx_adv.startTrigger.pastTrig = 0U;
        s_cmd_tx_adv.startTime = 0U;
    }
    s_cmd_tx_adv.pktConf.bFsOff = 0U;
    s_cmd_tx_adv.pktConf.bUseCrc = 1U;
    s_cmd_tx_adv.numHdrBits = 0U;
    s_cmd_tx_adv.pktLen = (uint16_t)((uint16_t)len + 1U);
    s_cmd_tx_adv.preTrigger.triggerType = TRIG_REL_START;
    s_cmd_tx_adv.preTime = ((uint32_t)preamble_ms * RF_SLOT_RAT_TICKS_PER_MS) +
                           RF_SLOT_TX_ADV_STARTUP_TICKS;
    s_cmd_tx_adv.syncWord = RF_cmdPropTx.syncWord;

    s_tx_adv_buf[0] = len;
    memcpy(&s_tx_adv_buf[1],
           payload,
           len);
    s_cmd_tx_adv.pPkt = s_tx_adv_buf;

    (void)RF_runCmd(s_rf_hnd_50k,
                    (RF_Op *)&s_cmd_tx_adv,
                    RF_PriorityNormal,
                    NULL,
                    0U);

    if (s_cmd_tx_adv.status != PROP_DONE_OK)
    {
        rf_slot_handle_fs_loss(RF_SLOT_PHY_50K,
                               s_cmd_tx_adv.status);
        s_stats.rf_errors++;
        return false;
    }

    return true;
}

rf_slot_rx_status_t rf_slot_local_rx(uint8_t ch,
                                     uint32_t end_rat,
                                     uint8_t *rx_buf,
                                     uint8_t rx_max_len,
                                     rf_slot_rx_result_t *res)
{
    return rf_slot_run_rx_window(RF_SLOT_PHY_50K,
                                 ch,
                                 0U,
                                 false,
                                 end_rat,
                                 rx_buf,
                                 rx_max_len,
                                 res);
}

bool rf_slot_local_tx_now(const uint8_t *payload,
                          uint8_t len)
{
    return rf_slot_tx_now_checked(RF_SLOT_PHY_50K,
                                  payload,
                                  len,
                                  NULL);
}

void rf_slot_get_stats(rf_slot_stats_t *stats)
{
    if (stats != NULL)
    {
        *stats = s_stats;
    }
}

void rf_slot_reset_stats(void)
{
    memset(&s_stats,
           0,
           sizeof(s_stats));
    s_stats.min_50k_tail_margin_ticks = INT32_MAX;
}
