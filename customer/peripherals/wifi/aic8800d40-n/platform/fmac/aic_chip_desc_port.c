/**
 * Copyright (C) 2018-2026 AICSemi Ltd.
 *
 * All Rights Reserved
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * aic_chip_desc platform data implementation.
 *
 * This file is the single data home for the former host-side CONFIG_AIC88xx
 * chip macros in the unified design: bus protocol behavior, power management
 * and protocol differences are all static data. To trim, delete other entries.
 *
 * Data sources (original macro locations, verified one by one when migrating):
 * - tx_hdr_crc8:       sdio_co.c tx header[3] / hal_co.c aicwf_hal_msg_push
 * - sdio_fc_reg_mask:  sdio_co.c masks SDIOWIFI_FLOWCTRL_MASK_REG after flowctrl read
 * - func_flag_tx_init: sdio_co.c / usb_co.c func_flag_tx static initial value
 * - sdio_wakeup_val:   sdio_co.c aicwf_sdio_bus_wakeup wakeup_reg_val
 * - sdio_sleep_ack_poll: sdio_co.c aicwf_sdio_bus_sleep_allow
 * - sdio_misc_int_path / sdio_intmaskf2_decode: sdio_co.c rx intstatus read
 * - msgcfm_poll_path:  sdio_co.c send_pkt 8801 cfm polling branch
 * - msg_fc_bypass:     sdio_co.c aicwf_sdio_tx_msg flow-control bypass (D80N=1 only,
 *                      as in the Linux aicsdio.c tx_msg chip special case; default 0=fc)
 * - sta_info_more_info: lmac_msg.h mm_get_sta_info_req.more_info (variable-length packing)
 * - supports_5g:      USE_5G macro (fhost_config.c channel table / rwnx_main.c stack_start)
 * - bt_support:       host aicbt_init / wifisetting BT coexistence gating
 *                     (derived from AIC_FEATURE_BT; 8801/DW silicon has no BT, always 0;
 *                      on DC only DC_H has BT firmware)
 */

#include "aic_chip_desc.h"

/* bt_support value source: default derived from the platform BT feature
 * (AIC_FEATURE_BT injected into DFLAGS by aic_cfg.mk); on DC only DC_H has BT fw. */
#ifdef AIC_FEATURE_BT
    #define AIC_BT_SUPPORT_DFLT     1
#else
    #define AIC_BT_SUPPORT_DFLT     0
#endif
#if defined(CONFIG_AIC8800DC_H) && defined(AIC_FEATURE_BT)
    #define AIC_BT_SUPPORT_DC       1
#else
    #define AIC_BT_SUPPORT_DC       0
#endif

static const struct aic_chip_desc aic_chip_desc_table[] =
{
    {
        .chipid             = AIC_CHIP_ID_8801,
        .tx_hdr_crc8        = 0,
        .sdio_fc_reg_mask   = 1,
        .func_flag_tx_init  = 1,
        .sdio_wakeup_val    = 0x01,
        .sdio_sleep_ack_poll = 1,
        .sdio_misc_int_path = 0,
        .sdio_intmaskf2_decode = 0,
        .msgcfm_poll_path   = 1,
        .msg_fc_bypass      = 0,
        .sta_info_more_info = 0,
        .supports_5g        = 0,
        .bt_support         = 0,   /* 8801 silicon has no BT */
    },
    {
        .chipid             = AIC_CHIP_ID_8800DC,
        .tx_hdr_crc8        = 0,
        .sdio_fc_reg_mask   = 1,
        .func_flag_tx_init  = 1,
        .sdio_wakeup_val    = 0x01,
        .sdio_sleep_ack_poll = 1,
        .sdio_misc_int_path = 0,
        .sdio_intmaskf2_decode = 0,
        .msgcfm_poll_path   = 0,
        .msg_fc_bypass      = 0,
        .sta_info_more_info = 0,
        .supports_5g        = 0,
        .bt_support         = AIC_BT_SUPPORT_DC,   /* only DC_H has BT firmware */
    },
    {
        .chipid             = AIC_CHIP_ID_8800DW,
        .tx_hdr_crc8        = 0,
        .sdio_fc_reg_mask   = 1,
        .func_flag_tx_init  = 1,
        .sdio_wakeup_val    = 0x01,
        .sdio_sleep_ack_poll = 1,
        .sdio_misc_int_path = 0,
        .sdio_intmaskf2_decode = 0,
        .msgcfm_poll_path   = 0,
        .msg_fc_bypass      = 0,
        .sta_info_more_info = 0,
        .supports_5g        = 0,
        .bt_support         = 0,   /* DW has no BT */
    },
    {
        .chipid             = AIC_CHIP_ID_8800D80,
        .tx_hdr_crc8        = 1,
        .sdio_fc_reg_mask   = 0,
        .func_flag_tx_init  = 0,
        .sdio_wakeup_val    = 0x11,
        .sdio_sleep_ack_poll = 0,
        .sdio_misc_int_path = 1,
        .sdio_intmaskf2_decode = 1,
        .msgcfm_poll_path   = 0,
        .msg_fc_bypass      = 0,
        .sta_info_more_info = 1,
        .supports_5g        = 1,
        .bt_support         = AIC_BT_SUPPORT_DFLT,
    },
    {
        .chipid             = AIC_CHIP_ID_8800D80N,
        .tx_hdr_crc8        = 1,
        .sdio_fc_reg_mask   = 0,
        .func_flag_tx_init  = 0,
        .sdio_wakeup_val    = 0x11,
        .sdio_sleep_ack_poll = 0,
        .sdio_misc_int_path = 1,
        .sdio_intmaskf2_decode = 1,
        .msgcfm_poll_path   = 0,
        .msg_fc_bypass      = 1,
        .sta_info_more_info = 1,
        .supports_5g        = 1,
        .bt_support         = AIC_BT_SUPPORT_DFLT,
    },
    /* DL-N: 2026-825 SDIO reference; V3 bus, F1, no message credit query. */
    {
        .chipid             = AIC_CHIP_ID_8800DLN,
        .tx_hdr_crc8        = 1,
        .sdio_fc_reg_mask   = 0,
        .func_flag_tx_init  = 0,
        .sdio_wakeup_val    = 0x11,
        .sdio_sleep_ack_poll = 0,
        .sdio_misc_int_path = 1,
        .sdio_intmaskf2_decode = 1,
        .msgcfm_poll_path   = 0,
        .msg_fc_bypass      = 1,
        .sta_info_more_info = 0,
        .supports_5g        = 0,
        .bt_support         = 0,
    },
    {
        .chipid             = AIC_CHIP_ID_8800D80X2,
        .tx_hdr_crc8        = 1,
        .sdio_fc_reg_mask   = 0,
        .func_flag_tx_init  = 0,
        .sdio_wakeup_val    = 0x11,
        .sdio_sleep_ack_poll = 0,
        .sdio_misc_int_path = 1,
        .sdio_intmaskf2_decode = 1,
        .msgcfm_poll_path   = 0,
        .msg_fc_bypass      = 0,
        .sta_info_more_info = 0,   /* X2 has no more_info (former macro: D80/D80N only) */
        .supports_5g        = 1,
        .bt_support         = AIC_BT_SUPPORT_DFLT,
    },
};

const struct aic_chip_desc *aic_chip_desc_lookup(uint16_t chipid)
{
    uint16_t i;

    for (i = 0; i < sizeof(aic_chip_desc_table) / sizeof(aic_chip_desc_table[0]); i++)
    {
        if (aic_chip_desc_table[i].chipid == chipid)
        {
            return &aic_chip_desc_table[i];
        }
    }
    return NULL;
}
