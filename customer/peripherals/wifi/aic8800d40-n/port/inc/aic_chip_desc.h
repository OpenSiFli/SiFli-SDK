/*
 * Copyright (C) 2018-2026 AICSemi Ltd.
 *
 * All Rights Reserved
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Chip description port interface - single library (one host lib for all chip families).
 *
 * The host side no longer uses CONFIG_AIC88xx chip macros: all chip differences
 * are collapsed into this descriptor table. The platform supplies per-chip
 * static data (platform/fmac/aic_chip_desc_port.c); the host dispatches by chipid at runtime.
 *
 * Precedent: aic_fw_port.h (platform supplies firmware data, host fetches it by fw_id).
 */

#ifndef _AIC_CHIP_DESC_H_
#define _AIC_CHIP_DESC_H_

#include "aic_porting_types.h"

/* Chip product ID — matches the AICWF_IC enum in host drv_api/inc/sys_api.h.
 * The port header does not depend on driver-internal headers, so IDs are defined here. */
#define AIC_CHIP_ID_8801        0
#define AIC_CHIP_ID_8800DC      1
#define AIC_CHIP_ID_8800DW      2
#define AIC_CHIP_ID_8800D80     3
#define AIC_CHIP_ID_8800D80N    4
#define AIC_CHIP_ID_8800D80X2   5
#define AIC_CHIP_ID_8800DLN     6
#define AIC_CHIP_ID_UNMATCHED   0xFFFF

struct aic_chip_desc
{
    /* matching chip product id (AIC_CHIP_ID_xxx) */
    uint16_t chipid;

    /* ---- SDIO/USB bus protocol behavior ----
     * (formerly CONFIG macros in sdio_co.c / usb_co.c / hal_co.c) */

    /* TX header[3] = CRC8(ponl-107); filled with 0 (reserved) when this is 0.
     * D80 family: 1; 8801/DC/DW: 0. Shared by hal msg push and sdio data header. */
    uint8_t tx_hdr_crc8;

    /* The SDIO flowctrl register value must be ANDed with
     * SDIOWIFI_FLOWCTRL_MASK_REG after read. D80 family: 0; 8801/DC/DW: 1. */
    uint8_t sdio_fc_reg_mask;

    /* Initial func_flag_tx value (false on D80 family, true otherwise).
     * func_flag_rx is always true, so it is not part of this table. */
    uint8_t func_flag_tx_init;

    /* ---- SDIO power management ---- */

    /* bus wakeup trigger register value: 8801/DC/DW = 0x01, D80 family = 0x11 */
    uint8_t sdio_wakeup_val;

    /* bus sleep needs an ack poll afterwards (func2 writeb + read back):
     * 8801/DC/DW = 1; D80 family = 0 (func1 writeb only) */
    uint8_t sdio_sleep_ack_poll;

    /* ---- SDIO RX interrupt/status read ---- */

    /* RX intstatus is read from misc_int_status_reg (D80 family);
     * when 0 it is read from block_cnt_reg (8801/DC/DW) */
    uint8_t sdio_misc_int_path;

    /* RX length is decoded via intmaskf2 (func2/byte/block mode), D80 family: 1 */
    uint8_t sdio_intmaskf2_decode;

    /* ---- 8801 specific ---- */

    /* msg TX cfm polling path (former CONFIG_AIC8801 send_pkt branch) */
    uint8_t msgcfm_poll_path;

    /* ---- msg channel flow control ---- */

    /* Bypass flow control for msg (hal msg) sends, i.e. do not query the
     * func1 flow_ctrl_reg credit. D80N FW keeps msg fc at 0, so this must be
     * 1 to send directly, as in Linux aicsdio.c aicwf_sdio_tx_msg. Default 0
     * = flow control (original behavior): a platform desc table without this
     * field is unchanged, no silent regression. DC/DW flow control comes from
     * func2 release (func_flag_tx), not this field (sdio_co.c sdio_msg_fc_enabled()). */
    uint8_t msg_fc_bypass;

    /* ---- FW protocol behavior ---- */

    /* Append the more_info byte when packing the variable-length
     * mm_get_sta_info_req (former CONFIG_AIC8800D80/D80N; D80X2 omits it) */
    uint8_t sta_info_more_info;

    /* ---- RF capabilities ---- */

    /* Support the 5GHz band (former USE_5G build macro, defined only for the
     * D80 family in aic_cfg.mk): D80/D80N/D80X2 = 1; 8801/DC/DW = 0.
     * Gates 5G entries in the channel table / regulatory domain and band setup. */
    uint8_t supports_5g;

    /* ---- BT capabilities ---- */

    /* Platform supports/enables BT (silicon capability + platform BT feature,
     * derived from AIC_FEATURE_BT on the platform side). Host behavior gate:
     *   1 runs aicbt_init to load the BT patch, wifisetting writes BT coex items;
     *   0 skips all of it (no more "try, fail, then work around").
     * Note: positive semantics, default 0 = disabled — unlike the inverted
     * default of msg_fc_bypass. BT is not loaded until a platform tree syncs
     * this field; each platform tree must explicitly set .bt_support = 1
     * to get BT (see aidoc/memory/SYNC_CHANGELOG.md 2026-10-13 and the pending
     * release chapter of docs/AICWF_CHANGELOG.md). With an uncached (NULL) desc,
     * the host falls back to the original behavior (try loading; inner chip/fw skip paths apply). */
    uint8_t bt_support;
};

/* Lookup interface — implemented by the platform (aic_chip_desc_port.c).
 * Returns NULL for a chipid that is not listed. */
const struct aic_chip_desc *aic_chip_desc_lookup(uint16_t chipid);

/* ---- host-side cache wrapper (host/driver/utils/src/aic_chip_desc.c) ----
 * Cached once probe resolves the chipid; upper layers then use it without lookup. */
void aic_chip_desc_cache_set(uint16_t chipid);
const struct aic_chip_desc *aic_chip_desc_get(void);
/* Cached chipid (AIC_CHIP_ID_xxx); returns AIC_CHIP_ID_UNMATCHED when not cached */
uint16_t aic_chip_desc_chipid_get(void);

#endif /* _AIC_CHIP_DESC_H_ */
