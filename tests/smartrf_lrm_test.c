#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "proto_v3.h"
#include "rf_link.h"
#include "smartrf_settings_lrm.h"

static uint32_t g_patch_cpe_calls;
static uint32_t g_patch_mce_calls;
static uint32_t g_patch_rfe_calls;

void rf_patch_cpe_sl_longrange(void)
{
    g_patch_cpe_calls++;
}

void rf_patch_mce_sl_longrange(void)
{
    g_patch_mce_calls++;
}

void rf_patch_rfe_sl_longrange(void)
{
    g_patch_rfe_calls++;
}

static bool override_contains(const uint32_t *table,
                              size_t count,
                              uint32_t value)
{
    size_t i;

    for (i = 0U; i < count; i++)
    {
        if (table[i] == value)
        {
            return true;
        }
    }
    return false;
}

static uint32_t calc_sl_lrm_airtime_us(uint32_t pream_bytes,
                                       uint32_t payload_len,
                                       uint32_t symbol_rate_sps)
{
    uint32_t pream_syms;
    uint32_t body_syms;
    uint32_t total_syms;

    pream_syms = (pream_bytes + 1U) * 64U;
    body_syms = (payload_len + 1U + 2U + 7U) * 32U;
    total_syms = pream_syms + body_syms;
    return (total_syms * 1000000U) / symbol_rate_sps;
}

static void test_rf_mode_and_patches(void)
{
    assert(RF_prop_sl_lr.rfMode == RF_MODE_PROPRIETARY_SUB_1);
    assert(RF_prop_sl_lr.cpePatchFxn != NULL);
    assert(RF_prop_sl_lr.mcePatchFxn != NULL);
    assert(RF_prop_sl_lr.rfePatchFxn != NULL);
    assert(RF_prop_sl_lr.cpePatchFxn != RF_prop_sl_lr.mcePatchFxn);
    assert(RF_prop_sl_lr.cpePatchFxn != RF_prop_sl_lr.rfePatchFxn);
    assert(RF_prop_sl_lr.mcePatchFxn != RF_prop_sl_lr.rfePatchFxn);

    RF_prop_sl_lr.cpePatchFxn();
    RF_prop_sl_lr.mcePatchFxn();
    RF_prop_sl_lr.rfePatchFxn();
    assert(g_patch_cpe_calls == 1U);
    assert(g_patch_mce_calls == 1U);
    assert(g_patch_rfe_calls == 1U);
}

static void test_radio_div_setup(void)
{
    assert(RF_cmdPropRadioDivSetup_sl_lr.commandNo == CMD_PROP_RADIO_DIV_SETUP);
    assert(RF_cmdPropRadioDivSetup_sl_lr.pNextOp == NULL);
    assert(RF_cmdPropRadioDivSetup_sl_lr.condition.rule == COND_NEVER);
    assert(RF_cmdPropRadioDivSetup_sl_lr.modulation.modType == 0x1U);
    assert(RF_cmdPropRadioDivSetup_sl_lr.modulation.deviation == 0x14U);
    assert(RF_cmdPropRadioDivSetup_sl_lr.symbolRate.preScale == 0xFU);
    assert(RF_cmdPropRadioDivSetup_sl_lr.symbolRate.rateWord == 0x3333U);
    assert(RF_cmdPropRadioDivSetup_sl_lr.symbolRate.decimMode == 0x0U);
    assert(RF_cmdPropRadioDivSetup_sl_lr.rxBw == 0x21U);
    assert(RF_cmdPropRadioDivSetup_sl_lr.preamConf.nPreamBytes == 2U);
    assert(RF_cmdPropRadioDivSetup_sl_lr.preamConf.preamMode == 0x0U);
    assert(RF_cmdPropRadioDivSetup_sl_lr.formatConf.nSwBits == 0x20U);
    assert(RF_cmdPropRadioDivSetup_sl_lr.formatConf.bBitReversal == 0x0U);
    assert(RF_cmdPropRadioDivSetup_sl_lr.formatConf.bMsbFirst == 0x0U);
    assert(RF_cmdPropRadioDivSetup_sl_lr.formatConf.fecMode == 0x8U);
    assert(RF_cmdPropRadioDivSetup_sl_lr.formatConf.whitenMode == 0x1U);
    assert(RF_cmdPropRadioDivSetup_sl_lr.config.frontEndMode == 0x0U);
    assert(RF_cmdPropRadioDivSetup_sl_lr.config.biasMode == 0x1U);
    assert(RF_cmdPropRadioDivSetup_sl_lr.config.analogCfgMode == 0x0U);
    assert(RF_cmdPropRadioDivSetup_sl_lr.config.bNoFsPowerUp == 0x0U);
    assert(RF_cmdPropRadioDivSetup_sl_lr.txPower == 0x46CBU);
    assert(RF_cmdPropRadioDivSetup_sl_lr.txPower == SMARTRF_LRM_TX_POWER_10DBM);
    assert(RF_cmdPropRadioDivSetup_sl_lr.pRegOverride == pOverrides_sl_lr);
    assert(RF_cmdPropRadioDivSetup_sl_lr.centerFreq == 0x01B1U);
    assert(RF_cmdPropRadioDivSetup_sl_lr.intFreq == (int16_t)(-32768));
    assert(RF_cmdPropRadioDivSetup_sl_lr.loDivider == 0x0AU);
}

static void test_overrides_table(void)
{
    size_t count = 0U;

    while (count < 64U && pOverrides_sl_lr[count] != END_OVERRIDE)
    {
        count++;
    }
    assert(count == 24U);
    assert(pOverrides_sl_lr[24] == 0xFFFFFFFFU);

    assert(override_contains(pOverrides_sl_lr,
                             count,
                             (uint32_t)MCE_RFE_OVERRIDE(1, 0, 0, 1, 0, 0)));
    assert(override_contains(pOverrides_sl_lr,
                             count,
                             0x18000280U));
    assert(override_contains(pOverrides_sl_lr,
                             count,
                             (uint32_t)HW_REG_OVERRIDE(0x505C, 0x0100)));
    assert(override_contains(pOverrides_sl_lr,
                             count,
                             (uint32_t)HW_REG_OVERRIDE(0x6088, 0x4116)));
    assert(override_contains(pOverrides_sl_lr,
                             count,
                             0x000288A3U));
    assert(!override_contains(pOverrides_sl_lr,
                              count,
                              (uint32_t)ADI_REG_OVERRIDE(0, 12, 0xF8)));
    assert((uint32_t)MCE_RFE_OVERRIDE(1, 0, 0, 1, 0, 0) == 0x00001107U);
    assert((uint32_t)HW_REG_OVERRIDE(0x505C, 0x0100) == 0x0100505CU);
    assert((uint32_t)HW_REG_OVERRIDE(0x6088, 0x4116) == 0x41166088U);
}

static void test_fs_tx_rx_and_payload_bounds(void)
{
    assert(RF_cmdFs_sl_lr.commandNo == CMD_FS);
    assert(RF_cmdFs_sl_lr.condition.rule == COND_NEVER);
    assert(RF_cmdFs_sl_lr.frequency == 0x01B1U);
    assert(RF_cmdFs_sl_lr.fractFreq == 0x3333U);

    assert(RF_cmdPropTx_sl_lr.commandNo == CMD_PROP_TX);
    assert(RF_cmdPropTx_sl_lr.condition.rule == COND_NEVER);
    assert(RF_cmdPropTx_sl_lr.pktConf.bFsOff == 0x0U);
    assert(RF_cmdPropTx_sl_lr.pktConf.bUseCrc == 0x1U);
    assert(RF_cmdPropTx_sl_lr.pktConf.bVarLen == 0x1U);
    assert(RF_cmdPropTx_sl_lr.pktLen == 0x14U);
    assert(RF_cmdPropTx_sl_lr.syncWord == SMARTRF_LRM_SYNC_WORD);
    assert(RF_cmdPropTx_sl_lr.syncWord == 0x930B51DEU);
    assert(RF_cmdPropTx_sl_lr.pPkt == NULL);

    assert(RF_cmdPropRx_sl_lr.commandNo == CMD_PROP_RX);
    assert(RF_cmdPropRx_sl_lr.condition.rule == COND_NEVER);
    assert(RF_cmdPropRx_sl_lr.pktConf.bFsOff == 0x0U);
    assert(RF_cmdPropRx_sl_lr.pktConf.bRepeatOk == 0x0U);
    assert(RF_cmdPropRx_sl_lr.pktConf.bRepeatNok == 0x1U);
    assert(RF_cmdPropRx_sl_lr.pktConf.bUseCrc == 0x1U);
    assert(RF_cmdPropRx_sl_lr.pktConf.bVarLen == 0x1U);
    assert(RF_cmdPropRx_sl_lr.rxConf.bAutoFlushIgnored == 0x1U);
    assert(RF_cmdPropRx_sl_lr.rxConf.bAutoFlushCrcErr == 0x1U);
    assert(RF_cmdPropRx_sl_lr.rxConf.bIncludeHdr == 0x1U);
    assert(RF_cmdPropRx_sl_lr.rxConf.bIncludeCrc == 0x0U);
    assert(RF_cmdPropRx_sl_lr.rxConf.bAppendRssi == 0x1U);
    assert(RF_cmdPropRx_sl_lr.rxConf.bAppendTimestamp == 0x1U);
    assert(RF_cmdPropRx_sl_lr.rxConf.bAppendStatus == 0x1U);
    assert(RF_cmdPropRx_sl_lr.syncWord == SMARTRF_LRM_SYNC_WORD);
    assert(RF_cmdPropRx_sl_lr.maxPktLen == 100U);
    assert(RF_cmdPropRx_sl_lr.maxPktLen == SMARTRF_LRM_MAX_PKT_LEN);
    assert(RF_cmdPropRx_sl_lr.maxPktLen >= PROTO_AGG_MAX_LEN_50K);
    assert(RF_cmdPropRx_sl_lr.endTrigger.triggerType == 0x1U);

    assert(RF_LINK_MAX_PAYLOAD >= PROTO_AGG_MAX_LEN_50K);
    assert(RF_LINK_MAX_PAYLOAD >= PROTO_AGG_MAX_LEN_LRM);
    assert(RF_LINK_MAX_PAYLOAD == SMARTRF_LRM_MAX_PKT_LEN);
}

static void test_airtime_budget(void)
{
    uint32_t agg_us;
    uint32_t ack_us;

    agg_us = calc_sl_lrm_airtime_us(SMARTRF_LRM_PREAM_BYTES,
                                    PROTO_AGG_MAX_LEN_LRM,
                                    SMARTRF_LRM_SYMBOL_RATE_SPS);
    ack_us = calc_sl_lrm_airtime_us(SMARTRF_LRM_PREAM_BYTES,
                                    PROTO_CHAIN_ACK_LEN,
                                    SMARTRF_LRM_SYMBOL_RATE_SPS);

    assert(PROTO_AGG_MAX_LEN_LRM == 51U);
    assert(PROTO_CHAIN_ACK_LEN == 6U);
    assert(agg_us == 107200U);
    assert(ack_us == 35200U);
    assert((agg_us + ack_us) == 142400U);
    assert((agg_us + ack_us) <= 155000U);
}

int main(void)
{
    test_rf_mode_and_patches();
    test_radio_div_setup();
    test_overrides_table();
    test_fs_tx_rx_and_payload_bounds();
    test_airtime_budget();

    printf("smartrf_lrm_test: PASS\n");
    return 0;
}
