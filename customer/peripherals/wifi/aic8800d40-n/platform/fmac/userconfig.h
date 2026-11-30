/*
 * Copyright (C) 2018-2024 AICSemi Ltd.
 *
 * All Rights Reserved
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef _USERCONFIG_H_
#define _USERCONFIG_H_

#include "aic_porting_types.h"

typedef struct
{
    uint8_t enable;
    uint8_t dsss;
    uint8_t ofdmlowrate_2g4;
    uint8_t ofdm64qam_2g4;
    uint8_t ofdm256qam_2g4;
    uint8_t ofdm1024qam_2g4;
    uint8_t ofdmlowrate_5g;
    uint8_t ofdm64qam_5g;
    uint8_t ofdm256qam_5g;
    uint8_t ofdm1024qam_5g;
} aic_txpwr_lvl_conf_t;

typedef struct
{
    uint8_t enable;
    int8_t pwrlvl_11b_11ag_2g4[12];
    int8_t pwrlvl_11n_11ac_2g4[10];
    int8_t pwrlvl_11ax_2g4[12];
} aic_txpwr_lvl_conf_v2_t;

typedef struct
{
    uint8_t enable;
    int8_t pwrlvl_11b_11ag_2g4[12];
    int8_t pwrlvl_11n_11ac_2g4[10];
    int8_t pwrlvl_11ax_2g4[12];
    int8_t pwrlvl_11a_5g[12];
    int8_t pwrlvl_11n_11ac_5g[10];
    int8_t pwrlvl_11ax_5g[12];
} aic_txpwr_lvl_conf_v3_t;

typedef struct
{
    uint8_t enable;
    int8_t pwrlvl_11b_11ag_2g4[12];
    int8_t pwrlvl_11n_11ac_2g4[10];
    int8_t pwrlvl_11ax_2g4[12];
    int8_t pwrlvl_11a_5g[8];
    int8_t pwrlvl_11n_11ac_5g[10];
    int8_t pwrlvl_11ax_5g[12];
    int8_t pwrlvl_11a_6g[8];
    int8_t pwrlvl_11n_11ac_6g[10];
    int8_t pwrlvl_11ax_6g[12];
} aic_txpwr_lvl_conf_v4_t;

typedef struct
{
    uint8_t enable;
    uint8_t dsss;
    uint8_t ofdmlowrate_2g4;
    uint8_t ofdm64qam_2g4;
    uint8_t ofdm256qam_2g4;
    uint8_t ofdm1024qam_2g4;
    uint8_t ofdmlowrate_5g;
    uint8_t ofdm64qam_5g;
    uint8_t ofdm256qam_5g;
    uint8_t ofdm1024qam_5g;
} aic_txpwr_idx_conf_t;

typedef struct
{
    uint8_t enable;
    int8_t chan_1_4;
    int8_t chan_5_9;
    int8_t chan_10_13;
    int8_t chan_36_64;
    int8_t chan_100_120;
    int8_t chan_122_140;
    int8_t chan_142_165;
} aic_txpwr_ofst_conf_t;

typedef struct
{
    int8_t enable;
    int8_t pwrofst2x_tbl_2g4[3][3];
    int8_t pwrofst2x_tbl_5g[3][6];
} aic_txpwr_ofst2x_conf_t;

typedef struct
{
    uint8_t enable;
    uint8_t pwrofst_flags;
    int8_t pwrofst2x_tbl_2g4_ant0[3][3];
    int8_t pwrofst2x_tbl_2g4_ant1[3][3];
    int8_t pwrofst2x_tbl_5g_ant0[6][3];
    int8_t pwrofst2x_tbl_5g_ant1[6][3];
    int8_t pwrofst2x_tbl_6g_ant0[15];
    int8_t pwrofst2x_tbl_6g_ant1[15];
} aic_txpwr_ofst2x_conf_v2_t;

typedef struct
{
    uint8_t enable;
    uint8_t xtal_cap;
    uint8_t xtal_cap_fine;
} aic_xtal_cap_conf_t;

//8800DCDW userconfig
typedef struct
{
    aic_txpwr_lvl_conf_t txpwr_lvl;
    aic_txpwr_lvl_conf_v2_t txpwr_lvl_v2;
    aic_txpwr_lvl_conf_v3_t txpwr_lvl_v3;
    aic_txpwr_lvl_conf_v4_t txpwr_lvl_v4;
    aic_txpwr_ofst_conf_t txpwr_ofst;
    aic_txpwr_ofst2x_conf_t txpwr_ofst2x;
    aic_txpwr_ofst2x_conf_v2_t txpwr_ofst2x_v2;
    aic_xtal_cap_conf_t xtal_cap;
} aic_userconfig_info_t;

typedef struct
{
    aic_txpwr_idx_conf_t txpwr_idx;
    aic_txpwr_ofst_conf_t txpwr_ofst;
    aic_xtal_cap_conf_t xtal_cap;
} aic_nvram_info_t;

extern aic_nvram_info_t aic_nvram_info;
extern aic_userconfig_info_t aic_userconfig_info;

/* [PLATFORM] WiFi settings parameter patch table {offset, value}
 * Mirrors the patch_tbl_wifisetting mechanism in SDK rom_patch.c: write FW parameter
 * fields directly through wifisetting_cfg_addr + offset; the host, during patch config, writes
 * them in one shot via SDIO/USB dbg mem write. Entries list fields one by one, not the whole wifi_settings_t layout.
 * offset is the byte offset relative to wifisetting_cfg_addr (4-byte aligned).
 * Master switch aic_wifi_patch_enable: 0 = table not applied, 1 = write entries (value may be 0).
 * Layout: concrete offset/value and per-chip differences are all maintained per chip in userconfig.c,
 * and the host only writes the table with no chip branches. */
typedef struct
{
    uint32_t offset; /* field offset relative to wifisetting_cfg_addr */
    uint32_t value;  /* 32-bit value to write */
} aic_wifi_patch_entry_t;

extern const uint8_t aic_wifi_patch_enable;
extern const aic_wifi_patch_entry_t aic_wifi_patch_tbl[];
extern const uint32_t aic_wifi_patch_tbl_num;

enum aicbtu_btport_type
{
    AICBTU_BTPORT_NULL,
    AICBTU_BTPORT_MB,
    AICBTU_BTPORT_UART,
};

/*  btmode
 * used for force bt mode,if not AICBSP_MODE_NULL
 * efuse valid and vendor_info will be invalid, even has beed set valid
*/
enum aicbtu_btmode_type
{
    AICBTU_BTMODE_BT_ONLY_SW = 0x0,    // bt only mode with switch
    AICBTU_BTMODE_BT_WIFI_COMBO,       // wifi/bt combo mode
    AICBTU_BTMODE_BT_ONLY,             // bt only mode without switch
    AICBTU_BTMODE_BT_ONLY_TEST,        // bt only test mode
    AICBTU_BTMODE_BT_WIFI_COMBO_TEST,  // wifi/bt combo test mode
    AICBTU_BTMODE_BT_ONLY_COANT,       // bt only mode with no external switch
    AICBTU_MODE_NULL = 0xFF,           // invalid value
};

/*  uart_baud
 * used for config uart baud when btport set to uart,
 * otherwise meaningless
*/
enum aicbtu_uart_baud_type
{
    AICBTU_UART_BAUD_115200     = 115200,
    AICBTU_UART_BAUD_921600     = 921600,
    AICBTU_UART_BAUD_1_5M       = 1500000,
    AICBTU_UART_BAUD_3_25M      = 3250000,
};

enum aicbtu_user_uart_flowctrl_type
{
    AICBTU_UART_FLOWCTRL_DISABLE = 0x0,    // uart without flow ctrl
    AICBTU_UART_FLOWCTRL_ENABLE,           // uart with flow ctrl
};

typedef struct
{
    uint32_t btmode;
    uint32_t btport;
    uint32_t uart_baud;
    uint32_t uart_flowctrl;
    uint32_t lpm_enable;
    uint32_t txpwr_lvl;
    uint8_t enable;
} aicbt_user_info_t;

extern aicbt_user_info_t aicbt_user_info;


/* define 1: DCDC mode, define 0: LDO mode */
enum
{
    VRF_LDO_MODE,
    VRF_DCDC_MODE,
};

#endif /* _USERCONFIG_H_ */

