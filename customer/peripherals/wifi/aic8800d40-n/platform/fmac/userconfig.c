/*
 * Copyright (C) 2018-2020 AICSemi Ltd.
 *
 * All Rights Reserved
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "userconfig.h"

//8800D userconfig drop
aic_nvram_info_t aic_nvram_info =
{
    .txpwr_idx = {
        .enable           = 1,
        .dsss             = 9,
        .ofdmlowrate_2g4  = 10,
        .ofdm64qam_2g4    = 10,
        .ofdm256qam_2g4   = 9,
        .ofdm1024qam_2g4  = 8,
        .ofdmlowrate_5g   = 11,
        .ofdm64qam_5g     = 9,
        .ofdm256qam_5g    = 9,
        .ofdm1024qam_5g   = 9
    },
    .txpwr_ofst = {
        .enable       = 1,
        .chan_1_4     = 0,
        .chan_5_9     = 0,
        .chan_10_13   = 0,
        .chan_36_64   = 3,
        .chan_100_120 = -15,
        .chan_122_140 = -7,
        .chan_142_165 = 3,
    },
    .xtal_cap = {
        .enable        = 0,
        .xtal_cap      = 24,
        .xtal_cap_fine = 31,
    },
};

aic_userconfig_info_t aic_userconfig_info =
{
    //8800D userconfig
    .txpwr_lvl = {
        .enable           = 1,
        .dsss             = 17,
        .ofdmlowrate_2g4  = 15,
        .ofdm64qam_2g4    = 14,
        .ofdm256qam_2g4   = 13,
        .ofdm1024qam_2g4  = 13,
        .ofdmlowrate_5g   = 15,
        .ofdm64qam_5g     = 14,
        .ofdm256qam_5g    = 13,
        .ofdm1024qam_5g   = 13
    },
    //8800DCDW userconfig
    .txpwr_lvl_v2 = {
        .enable             = 1,
        .pwrlvl_11b_11ag_2g4 =
        //1M,   2M,   5M5,  11M,  6M,   9M,   12M,  18M,  24M,  36M,  48M,  54M
        { 18,   18,   18,   18,   18,   18,   18,   18,   18,   18,   16,   16},
        .pwrlvl_11n_11ac_2g4 =
        //MCS0, MCS1, MCS2, MCS3, MCS4, MCS5, MCS6, MCS7, MCS8, MCS9
        { 18,   18,   18,   18,   18,   18,   16,   16,   16,   16},
        .pwrlvl_11ax_2g4 =
        //MCS0, MCS1, MCS2, MCS3, MCS4, MCS5, MCS6, MCS7, MCS8, MCS9, MCS10,MCS11
        { 18,   18,   18,   18,   18,   18,   16,   16,   16,   16,   15,   15},
    },
    //8800D40D80 userconfig
#if defined(CONFIG_AIC8800D80N)
    .txpwr_lvl_v3 = {  // D80N: aligned with Linux aic_userconfig_8800d80n.txt
        .enable             = 1,
        .pwrlvl_11b_11ag_2g4 =
        //1M,   2M,   5M5,  11M,  6M,   9M,   12M,  18M,  24M,  36M,  48M,  54M
        { 20,   20,   20,   20,   20,   20,   20,   20,   19,   19,   18,   18},
        .pwrlvl_11n_11ac_2g4 =
        //MCS0, MCS1, MCS2, MCS3, MCS4, MCS5, MCS6, MCS7, MCS8, MCS9
        { 18,   18,   18,   18,   16,   16,   16,   16,   15,   15},
        .pwrlvl_11ax_2g4 =
        //MCS0, MCS1, MCS2, MCS3, MCS4, MCS5, MCS6, MCS7, MCS8, MCS9, MCS10,MCS11
        { 18,   18,   18,   17,   17,   17,   17,   16,   16,   16,   15,   14},
        .pwrlvl_11a_5g =
        //NA,   NA,   NA,   NA,   6M,   9M,   12M,  18M,  24M,  36M,  48M,  54M
        { 0x80, 0x80, 0x80, 0x80, 18,   17,   17,   17,   17,   17,   17,   16},
        .pwrlvl_11n_11ac_5g =
        //MCS0, MCS1, MCS2, MCS3, MCS4, MCS5, MCS6, MCS7, MCS8, MCS9
        { 18,   18,   18,   17,   17,   17,   16,   15,   14,   14},
        .pwrlvl_11ax_5g =
        //MCS0, MCS1, MCS2, MCS3, MCS4, MCS5, MCS6, MCS7, MCS8, MCS9, MCS10,MCS11
        { 18,   18,   18,   17,   17,   17,   16,   15,   13,   13,   13,   13},
    },
#else
    .txpwr_lvl_v3 = {
        .enable             = 1,
        .pwrlvl_11b_11ag_2g4 =
        //1M,   2M,   5M5,  11M,  6M,   9M,   12M,  18M,  24M,  36M,  48M,  54M
        { 18,   18,   18,   18,   18,   18,   18,   18,   16,   16,   15,   15},
        .pwrlvl_11n_11ac_2g4 =
        //MCS0, MCS1, MCS2, MCS3, MCS4, MCS5, MCS6, MCS7, MCS8, MCS9
        { 18,   18,   18,   18,   16,   16,   15,   15,   14,   14},
        .pwrlvl_11ax_2g4 =
        //MCS0, MCS1, MCS2, MCS3, MCS4, MCS5, MCS6, MCS7, MCS8, MCS9, MCS10,MCS11
        { 18,   18,   18,   18,   16,   16,   15,   15,   14,   14,   13,   13},
        .pwrlvl_11a_5g =
        //NA,   NA,   NA,   NA,   6M,   9M,   12M,  18M,  24M,  36M,  48M,  54M
        { 0x80, 0x80, 0x80, 0x80, 18,   18,   18,   18,   16,   16,   15,   15},
        .pwrlvl_11n_11ac_5g =
        //MCS0, MCS1, MCS2, MCS3, MCS4, MCS5, MCS6, MCS7, MCS8, MCS9
        { 18,   18,   18,   18,   16,   16,   15,   15,   14,   14},
        .pwrlvl_11ax_5g =
        //MCS0, MCS1, MCS2, MCS3, MCS4, MCS5, MCS6, MCS7, MCS8, MCS9, MCS10,MCS11
        { 18,   18,   18,   18,   16,   16,   14,   14,   13,   13,   12,   12},
    },
#endif
#if defined(CONFIG_AIC8800D80X2)
    .txpwr_lvl_v4 = {  // D80X2: aligned with Linux aic_userconfig_8800d80x2.txt
        .enable             = 1,
        .pwrlvl_11b_11ag_2g4 =
        //1M,   2M,   5M5,  11M,  6M,   9M,   12M,  18M,  24M,  36M,  48M,  54M
        { 18,   18,   18,   18,   18,   18,   18,   18,   16,   16,   15,   15},
        .pwrlvl_11n_11ac_2g4 =
        //MCS0, MCS1, MCS2, MCS3, MCS4, MCS5, MCS6, MCS7, MCS8, MCS9
        { 18,   18,   18,   18,   16,   16,   15,   15,   14,   14},
        .pwrlvl_11ax_2g4 =
        //MCS0, MCS1, MCS2, MCS3, MCS4, MCS5, MCS6, MCS7, MCS8, MCS9, MCS10,MCS11
        { 18,   18,   18,   18,   16,   16,   15,   15,   14,   14,   13,   13},
        .pwrlvl_11a_5g =
        //6M,   9M,   12M,  18M,  24M,  36M,  48M,  54M
        { 18,   18,   18,   18,   16,   16,   15,   15},
        .pwrlvl_11n_11ac_5g =
        //MCS0, MCS1, MCS2, MCS3, MCS4, MCS5, MCS6, MCS7, MCS8, MCS9
        { 18,   18,   18,   18,   16,   16,   15,   15,   14,   14},
        .pwrlvl_11ax_5g =
        //MCS0, MCS1, MCS2, MCS3, MCS4, MCS5, MCS6, MCS7, MCS8, MCS9, MCS10,MCS11
        { 18,   18,   18,   18,   16,   16,   14,   14,   13,   13,   12,   12},
        .pwrlvl_11a_6g = { 0, 0, 0, 0, 0, 0, 0, 0 },
        .pwrlvl_11n_11ac_6g = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
        .pwrlvl_11ax_6g = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
    },
#endif
    //8800DCDW
    .txpwr_ofst = {
        .enable       = 0,
        .chan_1_4     = 0,
        .chan_5_9     = 0,
        .chan_10_13   = 0,
        .chan_36_64   = 0,
        .chan_100_120 = 0,
        .chan_122_140 = 0,
        .chan_142_165 = 0,
    },
    //8800D40D80
    .txpwr_ofst2x = {
        .enable       = 0,
        .pwrofst2x_tbl_2g4 =
        {
            // ch1-4, ch5-9, ch10-13
            {   0,    0,    0   }, // 11b
            {   0,    0,    0   }, // ofdm_highrate
            {   0,    0,    0   }, // ofdm_lowrate
        },
        .pwrofst2x_tbl_5g =
        {
            // ch42,  ch58, ch106,ch122,ch138,ch155
            {   0,    0,    0,    0,    0,    0   }, // ofdm_lowrate
            {   0,    0,    0,    0,    0,    0   }, // ofdm_highrate
            {   0,    0,    0,    0,    0,    0   }, // ofdm_midrate
        },
    },
    //8800D80X2 (aligned with Linux aic_userconfig_8800d80x2.txt: ofst_enable=0)
    .txpwr_ofst2x_v2 = {
        .enable       = 0,
        .pwrofst_flags = 0,
        .pwrofst2x_tbl_2g4_ant0 = { { 0, 0, 0 }, { 0, 0, 0 }, { 0, 0, 0 } },
        .pwrofst2x_tbl_2g4_ant1 = { { 0, 0, 0 }, { 0, 0, 0 }, { 0, 0, 0 } },
        .pwrofst2x_tbl_5g_ant0 =
        {
            // ch42,  ch58, ch106,ch122,ch138,ch155
            {   0,    0,    0   },
            {   0,    0,    0   },
            {   0,    0,    0   },
            {   0,    0,    0   },
            {   0,    0,    0   },
            {   0,    0,    0   },
        },
        .pwrofst2x_tbl_5g_ant1 =
        {
            // ch42,  ch58, ch106,ch122,ch138,ch155
            {   0,    0,    0   },
            {   0,    0,    0   },
            {   0,    0,    0   },
            {   0,    0,    0   },
            {   0,    0,    0   },
            {   0,    0,    0   },
        },
        .pwrofst2x_tbl_6g_ant0 = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
        .pwrofst2x_tbl_6g_ant1 = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
    },
    //8800DCDW
    .xtal_cap = {
        .enable        = 0,
        .xtal_cap      = 24,
        .xtal_cap_fine = 31,
    },
};

// [PLATFORM] WiFi settings parameter patch table - mirrors SDK rom_patch.c patch_tbl_wifisetting
// offset is relative to wifisetting_cfg_addr and 4-byte aligned; value may be 0.
// Master switch aic_wifi_patch_enable: 0 = table not applied, 1 = write entries one by one.
// Table contents are maintained per chip here; the host only writes the table with no chip branches; adding a chip only needs a new #elif branch.
#if defined(CONFIG_AIC8800D80) || defined(CONFIG_AIC8800D80N)
// AIC8818/8820 family layout (wifi_feature_param 12B): scan_active=0x1c, scan_passive=0x20
const uint8_t aic_wifi_patch_enable = 1;
const aic_wifi_patch_entry_t aic_wifi_patch_tbl[] =
{
    {0x01c, 30000},  /* scan_active_duration  (thresh_param + 0x10), 30ms */
    {0x020, 100000}, /* scan_passive_duration (thresh_param + 0x14), 100ms */

    /* rf_cal_cfg calibration-level mask -- D80N/D40N/M40N only, gated separately:
     *   dpd 16bit per group (2 bands x 3 rate groups), 0x1FFF = calibrate analog levels
     *   0~12 only, bypass 13~15; lof 8bit per group, 0x1F = calibrate levels 8~12 only.
     * Purpose: bypassing the high levels reduces calibration current; the target power
     * in real use is not supposed to require them.
     * D80 has a different layout (user_ext_flags: D80=0x0188 vs D80N=0x017c, 0xC apart),
     * so this offset range cannot be shared with D80. To enable, replace #if 0 with
     *     #if defined(CONFIG_AIC8800D80N)
     * after confirming the rf_cal_cfg offset and the neighbouring field values for the
     * target FW version (U02/g9f0ce24 and U02C/gefb5b4e layouts may differ); a 32-bit
     * word write overwrites the bytes on both sides. */
#if 0 /* Enable only after verifying the rf_cal_cfg layout for each D80N firmware branch. */
    {0x0198, 0x1FFF1FFF},
    {0x019C, 0x1FFF1FFF},
    {0x01A0, 0x1FFF1FFF},
    {0x01A4, 0x1F1F1F1F},
    {0x01A8, 0x00001F1F},
#endif
};
#else
// wifi_settings layout for this chip is unconfirmed: placeholder entries, kept inactive by the master switch
const uint8_t aic_wifi_patch_enable = 0;
const aic_wifi_patch_entry_t aic_wifi_patch_tbl[] =
{
    {0x000, 0},
};
#endif

const uint32_t aic_wifi_patch_tbl_num =
    sizeof(aic_wifi_patch_tbl) / sizeof(aic_wifi_patch_tbl[0]);

//bt param config
/* BT antenna mode - aligned with the Linux SDIO baseline (aic8800_bsp/aic_bsp_driver.c + aic_bsp_driver.h):
 *   D80 / D80N / D80X2 : COANT (AICBT_BTMODE_DEFAULT_8800d80* = BT_ONLY_COANT)
 *   DC / DW            : COMBO (fixed to BT_WIFI_COMBO inside the driver)
 * If misconfigured, the stack still comes up but nothing is received over the air (phones cannot see BLE advertisements / BT does not work). */
#if defined(CONFIG_AIC8800D80) || defined(CONFIG_AIC8800D80N) || \
    defined(CONFIG_AIC8800D80X2)
    #define AICBTU_BTMODE_DEFAULT   AICBTU_BTMODE_BT_ONLY_COANT
#else
    #define AICBTU_BTMODE_DEFAULT   AICBTU_BTMODE_BT_WIFI_COMBO
#endif

/* This symbol must always be defined: the prebuilt host library references it unconditionally via extern (aic_bt_driver.c /
 * rwnx_main.c), and removing it breaks the link. When the platform does not enable the BT feature (AIC_FEATURE_BT),
 * the contents are left empty (.enable=0, .btport=NULL); the host gates on desc->bt_support and
 * will not consume this configuration. */
aicbt_user_info_t aicbt_user_info =
{
#if defined(AIC_FEATURE_BT)
#if defined(AIC_HCI_OVER_SDIO)
    /* Mailbox HCI: BT only usable together with the WiFi firmware. */
    .btmode        = AICBTU_BTMODE_DEFAULT,
    .btport        = AICBTU_BTPORT_MB,
#else
    .btmode        = AICBTU_BTMODE_DEFAULT,
    .btport        = AICBTU_BTPORT_UART,
#endif
    .uart_baud     = AICBTU_UART_BAUD_921600,
    .uart_flowctrl = AICBTU_UART_FLOWCTRL_DISABLE,
    .lpm_enable    = 0,
    .txpwr_lvl     = 0x00006f2f,
    .enable        = 1
#else
    .btport        = AICBTU_BTPORT_NULL,
    .enable        = 0
#endif
};

/* DL-N defaults from aic_userconfig_8800dln.txt (Android reference).
 * Kept separate so DC/DL/D80/D80N RF profiles do not change.
 * Referenced unconditionally by the host library, so it must always be defined. */
#include "aic_dln_config.h"
const struct aic_dln_rf_config aic_dln_rf =
{
    .level_enable = 1,
    .legacy = {18, 18, 18, 18, 18, 18, 18, 18, 16, 16, 15, 15},
    .ht = {18, 18, 18, 18, 16, 16, 15, 15, 14, 14},
    .he = {18, 18, 18, 18, 16, 16, 15, 15, 14, 14, 13, 13},
    .adjustment_enable = 0,
    .offset_enable = 0,
};





