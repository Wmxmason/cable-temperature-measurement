#include <stddef.h>

#include "smartrf_settings_lrm.h"

#include DeviceFamily_constructPath(rf_patches/rf_patch_cpe_sl_longrange.h)
#include DeviceFamily_constructPath(rf_patches/rf_patch_mce_sl_longrange.h)
#include DeviceFamily_constructPath(rf_patches/rf_patch_rfe_sl_longrange.h)

/*
 * CC1310 433 MHz 5 kbps SimpleLink Long Range (SL-LRM) 射频配置：
 * 参数逐项对齐 TI CC13x0 SDK 4.20.02.07 CC1350_LAUNCHXL_433
 * smartrf_settings_predefined.c；自制板使用差分外偏置 10 dBm 且不启用
 * CCFG_FORCE_VDDR_HH，因此不含 ADI_REG_OVERRIDE(0, 12, 0xF8)。
 */

/* TI-RTOS 射频模式对象（挂接 CPE / MCE / RFE 三个 SL-LRM 补丁）。 */
RF_Mode RF_prop_sl_lr =
{
    .rfMode = RF_MODE_PROPRIETARY_SUB_1,
    .cpePatchFxn = &rf_patch_cpe_sl_longrange,
    .mcePatchFxn = &rf_patch_mce_sl_longrange,
    .rfePatchFxn = &rf_patch_rfe_sl_longrange
};

/* CMD_PROP_RADIO_DIV_SETUP 寄存器覆盖表（共 25 项，以 0xFFFFFFFF 结束）。 */
uint32_t pOverrides_sl_lr[] =
{
    /* override_use_patch_simplelink_long_range.xml: MCE/RFE RAM patch */
    MCE_RFE_OVERRIDE(1, 0, 0, 1, 0, 0),
    /* override_synth_prop_430_510_div10_lbw60k.xml: RTRIM = 7 */
    HW_REG_OVERRIDE(0x4038, 0x0037),
    /* Synth: Set Fref to 4 MHz */
    (uint32_t)0x000684A3U,
    /* Synth: Configure fine calibration setting */
    HW_REG_OVERRIDE(0x4020, 0x7F00),
    /* Synth: Configure fine calibration setting */
    HW_REG_OVERRIDE(0x4064, 0x0040),
    /* Synth: Configure fine calibration setting */
    (uint32_t)0xB1070503U,
    /* Synth: Configure fine calibration setting */
    (uint32_t)0x05330523U,
    /* Synth: Set loop bandwidth after lock to 60 kHz */
    (uint32_t)0x40410583U,
    /* Synth: Set loop bandwidth after lock to 60 kHz */
    (uint32_t)0x32CC0603U,
    /* Synth: Set loop bandwidth after lock to 60 kHz */
    (uint32_t)0x00010623U,
    /* Synth: VCO LDO VCOLDOCFG = 0x9F (voltage input reference) */
    ADI_REG_OVERRIDE(1, 4, 0x9F),
    /* Synth: Synth LDO SLDOCTL0.COMP_CAP = 1 */
    ADI_HALFREG_OVERRIDE(1, 7, 0x4, 0x4),
    /* Synth: Use 24 MHz XOSC as synth clock, enable extra PLL filtering */
    (uint32_t)0x02010403U,
    /* Synth: Configure extra PLL filtering */
    (uint32_t)0x00108463U,
    /* Synth: Increase synth programming timeout (0x04B0 RAT ticks = 300 us) */
    (uint32_t)0x04B00243U,
    /* override_synth_disable_bias_div10.xml: disable divider bias */
    HW32_ARRAY_OVERRIDE(0x405C, 1),
    /* Synth: Set divider bias to disabled (specific for loDivider = 10) */
    (uint32_t)0x18000280U,
    /* override_phy_rx_aaf_bw_0xd.xml: IFAMPCTL3[7:4] = 0xD */
    ADI_HALFREG_OVERRIDE(0, 61, 0xF, 0xD),
    /* override_phy_gfsk_rx.xml: LNA bias current trim offset = 3 */
    (uint32_t)0x00038883U,
    /* Rx: Freeze RSSI on sync found event */
    HW_REG_OVERRIDE(0x6084, 0x35F1),
    /* override_phy_gfsk_pa_ramp_agc_reflevel_0x16.xml */
    HW_REG_OVERRIDE(0x6088, 0x4116),
    /* Tx: Configure PA ramping setting */
    HW_REG_OVERRIDE(0x608C, 0x8213),
    /* override_phy_long_range_dsss2.xml: DSSS SF = 2 */
    HW_REG_OVERRIDE(0x505C, 0x0100),
    /* override_phy_rx_rssi_offset_neg2db.xml: external bias + diff (-2 dB) */
    (uint32_t)0x000288A3U,
    (uint32_t)0xFFFFFFFFU
};

/* CMD_PROP_RADIO_DIV_SETUP（433 MHz，5 kbps SL-LRM，差分外偏置，10 dBm）。 */
rfc_CMD_PROP_RADIO_DIV_SETUP_t RF_cmdPropRadioDivSetup_sl_lr =
{
    .commandNo = 0x3807U,
    .status = 0x0000U,
    .pNextOp = NULL,
    .startTime = 0x00000000U,
    .startTrigger.triggerType = 0x0U,
    .startTrigger.bEnaCmd = 0x0U,
    .startTrigger.triggerNo = 0x0U,
    .startTrigger.pastTrig = 0x0U,
    .condition.rule = 0x1U,
    .condition.nSkip = 0x0U,
    .modulation.modType = 0x1U,
    .modulation.deviation = 0x14U,
    .symbolRate.preScale = 0xFU,
    .symbolRate.rateWord = 0x3333U,
    .symbolRate.decimMode = 0x0U,
    .rxBw = 0x21U,
    .preamConf.nPreamBytes = SMARTRF_LRM_PREAM_BYTES,
    .preamConf.preamMode = 0x0U,
    .formatConf.nSwBits = 0x20U,
    .formatConf.bBitReversal = 0x0U,
    .formatConf.bMsbFirst = 0x0U,
    .formatConf.fecMode = 0x8U,
    .formatConf.whitenMode = 0x1U,
    .config.frontEndMode = 0x0U,
    .config.biasMode = 0x1U,
    .config.analogCfgMode = 0x0U,
    .config.bNoFsPowerUp = 0x0U,
    .txPower = SMARTRF_LRM_TX_POWER_10DBM,
    .pRegOverride = pOverrides_sl_lr,
    .centerFreq = 0x01B1U,
    .intFreq = (int16_t)(-32768),
    .loDivider = 0x0AU
};

/* CMD_FS（默认锁定逻辑信道 0：433.20 MHz）。 */
rfc_CMD_FS_t RF_cmdFs_sl_lr =
{
    .commandNo = 0x0803U,
    .status = 0x0000U,
    .pNextOp = NULL,
    .startTime = 0x00000000U,
    .startTrigger.triggerType = 0x0U,
    .startTrigger.bEnaCmd = 0x0U,
    .startTrigger.triggerNo = 0x0U,
    .startTrigger.pastTrig = 0x0U,
    .condition.rule = 0x1U,
    .condition.nSkip = 0x0U,
    .frequency = 0x01B1U,
    .fractFreq = 0x3333U,
    .synthConf.bTxMode = 0x0U,
    .synthConf.refFreq = 0x0U,
    .__dummy0 = 0x00U,
    .__dummy1 = 0x00U,
    .__dummy2 = 0x00U,
    .__dummy3 = 0x0000U
};

/* CMD_PROP_TX（变长包，硬件 CRC，保持频综开启）。 */
rfc_CMD_PROP_TX_t RF_cmdPropTx_sl_lr =
{
    .commandNo = 0x3801U,
    .status = 0x0000U,
    .pNextOp = NULL,
    .startTime = 0x00000000U,
    .startTrigger.triggerType = 0x0U,
    .startTrigger.bEnaCmd = 0x0U,
    .startTrigger.triggerNo = 0x0U,
    .startTrigger.pastTrig = 0x0U,
    .condition.rule = 0x1U,
    .condition.nSkip = 0x0U,
    .pktConf.bFsOff = 0x0U,
    .pktConf.bUseCrc = 0x1U,
    .pktConf.bVarLen = 0x1U,
    .pktLen = 0x14U,
    .syncWord = SMARTRF_LRM_SYNC_WORD,
    .pPkt = NULL
};

/* CMD_PROP_RX（变长包，自动丢弃 CRC 错误帧，附加 RSSI/时间戳/状态）。 */
rfc_CMD_PROP_RX_t RF_cmdPropRx_sl_lr =
{
    .commandNo = 0x3802U,
    .status = 0x0000U,
    .pNextOp = NULL,
    .startTime = 0x00000000U,
    .startTrigger.triggerType = 0x0U,
    .startTrigger.bEnaCmd = 0x0U,
    .startTrigger.triggerNo = 0x0U,
    .startTrigger.pastTrig = 0x0U,
    .condition.rule = 0x1U,
    .condition.nSkip = 0x0U,
    .pktConf.bFsOff = 0x0U,
    .pktConf.bRepeatOk = 0x0U,
    .pktConf.bRepeatNok = 0x1U,
    .pktConf.bUseCrc = 0x1U,
    .pktConf.bVarLen = 0x1U,
    .pktConf.bChkAddress = 0x0U,
    .pktConf.endType = 0x0U,
    .pktConf.filterOp = 0x0U,
    .rxConf.bAutoFlushIgnored = 0x1U,
    .rxConf.bAutoFlushCrcErr = 0x1U,
    .rxConf.bIncludeHdr = 0x1U,
    .rxConf.bIncludeCrc = 0x0U,
    .rxConf.bAppendRssi = 0x1U,
    .rxConf.bAppendTimestamp = 0x1U,
    .rxConf.bAppendStatus = 0x1U,
    .syncWord = SMARTRF_LRM_SYNC_WORD,
    .maxPktLen = SMARTRF_LRM_MAX_PKT_LEN,
    .address0 = 0x00U,
    .address1 = 0x00U,
    .endTrigger.triggerType = 0x1U,
    .endTrigger.bEnaCmd = 0x0U,
    .endTrigger.triggerNo = 0x0U,
    .endTrigger.pastTrig = 0x0U,
    .endTime = 0x00000000U,
    .pQueue = NULL,
    .pOutput = NULL
};
