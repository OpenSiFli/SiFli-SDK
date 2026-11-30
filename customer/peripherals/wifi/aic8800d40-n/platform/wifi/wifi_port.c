/*
 * Copyright (C) 2018-2024 AICSemi Ltd.
 *
 * All Rights Reserved
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * WiFi core lifecycle, event handling, and platform configuration.
 */

#include "wifi_port_priv.h"
#include "wifi_api.h"
#include "cli_api.h"
#include "netif_api.h"
#include "sdio_api.h"
#include "sys_api.h"
#include "fmac_port.h"
#include "sdio_port.h"
#include "netif_port.h"
#include "aic_log.h"
#include "aic_bt_host.h" /* BT host unified entry (reverse-synced 2026-10-21) */
#include <string.h>

/* ============================================================
 * Global state
 * ============================================================ */

int g_athandle = 0;

struct aic_wifi_dev aicwf_wifi_dev =
{
    .wifi_mode = WIFI_MODE_UNKNOWN,
};

int g_vendor_specific_apple = 0;
wifi_priv_event_cb priv_aic_wifi_event_cb = NULL;
static uint8_t wifi_auto_start = 0;

/* Common event extension callback (upper frameworks/apps consume all events, e.g.
 * the RT-Thread rt_wlan bridge). Distinct from priv_aic_wifi_event_cb (signature
 * (MAC_addr,mode), MAC/mode notification): this one receives (AIC_WIFI_EVENT,
 * aic_wifi_event_data). Optional, NULL-guarded, zero cost if unregistered; the old
 * m_xxx_handle statics had no entry and were removed with their switch branches. */
static aic_wifi_event_cb m_ext_event_cb = NULL;

void aic_wifi_cmd(char *atcmd, unsigned int athandle, unsigned char chan_num);
void wifi_driver_action(unsigned int act);

/**
 * @brief Set the WiFi config flag
 * @param value Config state; 1 = configured
 */
void SetWifiConfigFlag(uint8_t value)
{
    DBG_APP_INF("%s %d\n", __func__, value);
    aicwf_wifi_dev.wifi_config_st = value;
}

/**
 * @brief Get the WiFi config flag
 * @return Current config state value
 */
unsigned char GetWifiConfigFlag(void)
{
    return aicwf_wifi_dev.wifi_config_st;
}

/**
 * @brief Get the current WiFi working mode
 * @return WiFi mode, see the AIC_WIFI_MODE enum
 */
int aic_wifi_get_mode(void)
{
    return aicwf_wifi_dev.wifi_mode;
}

/**
 * @brief Get the WiFi BSS status
 *
 * Return the WiFi status from the config flag and the actual AP running state:
 * - Configured and AP started: 1
 * - Configured but AP not started: 0
 * - Not configured: 0xff
 *
 * @return 0 = AP stopped, 1 = AP started, 0xff = not configured
 */
uint8_t GetWifiStatus(void)
{
    if (aicwf_wifi_dev.wifi_config_st == 1)
    {
        if (app_wlan_status() == UAP_BSS_START)
            return 1;
        else
            return 0;
    }
    else
    {
        return 0xff;
    }
}

/**
 * @brief Get the WiFi MAC address (internal)
 * @param wifi_mac Output buffer for the 6-byte MAC address
 * @return Always returns 0
 */
static int aicwf_get_wifi_mac(uint8_t *wifi_mac)
{
    uint8_t *mac;
    mac = aic_get_mac_address();
    memcpy(wifi_mac, mac, 6);
    DBG_APP_INF("%s :%x:%x:%x:%x:%x:%x\n", __func__,
                wifi_mac[0], wifi_mac[1], wifi_mac[2], wifi_mac[3], wifi_mac[4], wifi_mac[5]);
    return 0;
}

/**
 * @brief Get the WiFi MAC address
 * @param macbuf Output buffer for the 6-byte MAC address
 * @return Always returns 0
 */
int GetMACAddr(uint8_t *macbuf)
{
    DBG_APP_INF("%s\n", __func__);
    aicwf_get_wifi_mac(macbuf);
    return 0;
}

/**
 * @brief Case-insensitive string comparison
 * @param s1 First string
 * @param s2 Second string
 * @param n  Maximum number of characters to compare
 * @return 0 = equal, positive = s1 > s2, negative = s1 < s2
 */
int strncasecmp(const char *s1, const char *s2, size_t n)
{
    int c1, c2;
    while (n > 0)
    {
        c1 = *((unsigned char *)(s1++));
        if (c1 >= 'A' && c1 <= 'Z')
            c1 = c1 + ('a' - 'A');
        c2 = *((unsigned char *)(s2++));
        if (c2 >= 'A' && c2 <= 'Z')
            c2 = c2 + ('a' - 'A');
        if (c1 != c2)
        {
            return (c1 - c2);
        }
        if (c1 == '\0')
        {
            return 0;
        }
        --n;
    }
    return 0;
}

/**
 * @brief Get the WiFi init status
 * @return WiFi init status value (set by the driver init task)
 */
uint8_t GetWiFiInitStat(void)
{
    DBG_APP_INF("%s->>%d\n", __func__, aicwf_wifi_dev.wifi_init_status);
    return aicwf_wifi_dev.wifi_init_status;
}

/**
 * @brief Driver operation gate (is the WiFi driver ready for an operation)
 *
 * [BUGFIX] (reset common backport) Upper layers calling start/stop during the
 * reset teardown/reinit window would concurrently touch released resources
 * (CPU Exception) or hang waiting for an ack from a stopped driver (30s timeout).
 * Two conditions are checked together; either one failing rejects the call:
 * 1) chip_online: cleared at the aic_wifi_close entry, set again on successful
 *    re-open, which exactly covers the close/teardown/reinit window;
 * 2) wifi_init_status: rejects "init not finished / re-init failed".
 *
 * Note: wifi_driver_action(RESET) itself is the recovery path and must not be
 * gated here.
 *
 * @param caller caller function name (__func__), used for the reject log only
 * @return 1 = allowed, 0 = rejected
 */
int wifi_driver_op_allow(const char *caller)
{
    if (!wifi_chip_status_get() || !aicwf_wifi_dev.wifi_init_status)
    {
        DBG_APP_ERR("wifi_driver_op: %s reject (chip_online=%d init_status=%d)\n",
                    caller, wifi_chip_status_get(), aicwf_wifi_dev.wifi_init_status);
        return 0;
    }
    return 1;
}

/**
 * @brief Get the WPS config method string
 * @return Config method string ("push_button keypad")
 */
const char *aic_get_wps_configmethod(void)
{
    const char *cm = "push_button keypad";
    return cm;
}

/**
 * @brief Get the WPS manufacturer name
 * @return Manufacturer name ("AIC")
 */
const char *aic_get_wps_Manufac(void)
{
    const char *cm = "AIC";
    return cm;
}

/**
 * @brief Get the WPS model name
 * @return Model name ("AIC-8800D")
 *
 * [PLATFORM] The WPS ModelName is only a device identifier in WPS exchanges and
 * is unrelated to the chip model, so a generic string is returned for every
 * chip. This also removes the conditional branches (and the link failure when
 * no chip macro is defined).
 */
const char *aic_get_wps_ModelName(void)
{
    const char *cm = "AIC-8800D";
    return cm;
}

/**
 * @brief Get the WPS serial number
 * @return Serial number string ("12345")
 */
const char *aic_get_wps_SerialNum(void)
{
    const char *cm = "12345";
    return cm;
}

/**
 * @brief Get the WPS model number
 * @return Model number string ("123")
 */
const char *aic_get_wps_ModelNum(void)
{
    const char *cm = "123";
    return cm;
}

/**
 * @brief Get the WPS device name
 * @return Device name string ("E5576-821")
 */
const char *aic_get_wps_DeviceName(void)
{
    const char *cm = "E5576-821";
    return cm;
}

/**
 * @brief Get the WPA config extra flag
 * @return Config extra flag (0x0)
 */
unsigned char aic_get_wpas_config_extra(void)
{
    return 0x0;
}

/**
 * @brief Get the ACS (automatic channel selection) noise parameters
 * @param fix  Output fixed flag
 * @param n24g Output 2.4 GHz noise value (dBm)
 * @param n5g  Output 5 GHz noise value (dBm)
 */
void aic_get_acs_noise(unsigned char *fix, signed char *n24g, signed char *n5g)
{
    *fix = 1;
    *n24g = -89;
    *n5g = -92;
}

/**
 * @brief Get the ACS channel weight factors
 * @return Channel weight factor string, e.g. "1:0.98 6:0.98 11:0.98"
 */
const char *aic_get_acs_chfactor(void)
{
    const char *fc =  "1:0.98 6:0.98 11:0.98";
    return fc;
}

/**
 * @brief Get the ACS scan count
 * @return Scan count (5)
 */
unsigned char aic_get_acs_scan_num(void)
{
    return 5;
}

/**
 * @brief Get the power-save level
 * @return Power-save level (5)
 */
unsigned char aic_get_ps_level(void)
{
    return 5;
}

/**
 * @brief Get the saved MAMT config value
 * @return Config value (20)
 */
unsigned int aic_config_mamt_saved(void)
{
    return 20;
}

/**
 * @brief Set the WiFi working mode
 *
 * Decide the WiFi mode from the firmware type and the mode argument; RF test mode
 * can be entered via the firmware type flag or production mode.
 *
 * @param mode Target WiFi mode
 */
void wifi_set_default_mode(void)
{
    unsigned char fwtype = aicwf_get_wifi_fw_type();
    struct aic_wifi_dev *wifidev = &aicwf_wifi_dev;

    if (fwtype & 0x02)
        wifidev->wifi_mode = WIFI_MODE_RFTEST;
    else if (aicwf_hal_IsInProduction_Mode() && (fwtype & 0x04))
        wifidev->wifi_mode = WIFI_MODE_RFTEST;

    if ((fwtype & 0x05) == 0x05)
    {
        wifidev->wifi_mode = WIFI_MODE_UNKNOWN;
    }

    /* [PLATFORM] No AT/factory fwtype: keep the combo fmac path (the mailbox HCI
       needs the WiFi firmware started). Note: UNKNOWN is no longer mapped to STA:
       init treats UNKNOWN as STA (only RFTEST splits firmware) and
       REBOOT_CLOSE->OPEN already inits as UNKNOWN. A phantom STA marker would make
       the first AP start wrongly take the "STA+AP concurrent" branch (APSTA), block
       the first P2P start behind the "exit STA first" gate, run the first STA through
       the entity-less reconnect chain and open netif TX/RX with no data plane; UNKNOWN = idle/no-role. */
}

/**
 * @brief Force the WiFi working mode (current state is not checked)
 *
 * Set both platform (wifi_mode) and driver (rwnx_hw->mode) modes in sync.
 * Usually triggered externally (e.g. AT command) plus wifi_driver_action(0x03).
 *
 * @param mode Target WiFi mode
 */
void wifi_set_mode(AIC_WIFI_MODE mode)
{
    struct aic_wifi_dev *wifidev = &aicwf_wifi_dev;

    /* Sync platform/driver modes so the reset path can deinit/init the target mode */
    wifidev->wifi_mode = mode;
    aic_wifi_mode_set((int)mode);
}

/**
 * @brief Switch the WiFi working mode
 *
 * If the target mode differs from the current one and the current mode is not
 * WIFI_MODE_UNKNOWN, return -1 to indicate the current mode must be exited first.
 * When the mode is allowed, switch to the target via aic_wifi_mode_set.
 *
 * @param mode Target WiFi mode
 * @return 0 = success, -1 = current mode must be exited first
 */
int wifi_switch_mode(AIC_WIFI_MODE mode)
{
    struct aic_wifi_dev *wifidev = &aicwf_wifi_dev;
    AIC_WIFI_MODE cur = wifidev->wifi_mode;

    /* [BUGFIX] (reset common backport) Reject while the teardown window is open,
     * so upper-layer start/stop cannot race with resource release. The gate
     * implementation is in wifi_driver_op_allow() (see its comment). */
    if (!wifi_driver_op_allow(__func__))
    {
        return -1;
    }

    if (cur == mode || cur == WIFI_MODE_UNKNOWN)
    {
        /* Keep platform role in sync — netif TX/RX gates on aicwf_wifi_dev.wifi_mode */
        wifidev->wifi_mode = mode;
        aic_wifi_mode_set((int)mode);
        return 0;
    }

    /* [BUGFIX] (common backport, observed on the T33 integration tree) STA + SoftAP
     * concurrency only allows "STA connects first -> AP starts later" (AP follows the
     * STA channel). With a single radio and no MCC, AP->STA must not be allowed to go
     * concurrent: it would set APSTA first, create/tear the concurrent iface, and then
     * the host wlan_start_sta returns -12, leaving a stale AP iface and opening the tx
     * crash window during ap stop. AP->STA falls through to the -1 return at the end of
     * this function so the caller is told to exit the current mode first. */
    if ((cur == WIFI_MODE_STA && mode == WIFI_MODE_AP) ||
            (cur == WIFI_MODE_APSTA &&
             (mode == WIFI_MODE_STA || mode == WIFI_MODE_AP || mode == WIFI_MODE_APSTA)))
    {
        DBG_APP_INF("%s: concurrent cur=%d + %d -> APSTA\n", __func__, cur, mode);
        wifidev->wifi_mode = WIFI_MODE_APSTA;
        aic_wifi_mode_set((int)WIFI_MODE_APSTA);
        return 0;
    }

#ifdef CONFIG_P2P_SUPPORT
    /* APP2P concurrency has a fixed start order: P2P first, then AP (same as STA
     * then AP). If AP starts first, the P2P GO can only follow the AP channel
     * (including the ACS-selected one), and phones cannot find the GO on a
     * non-discovery 5 GHz channel (e.g. ch44); so reject P2P while AP runs: ap stop first */
    if ((cur == WIFI_MODE_P2P && mode == WIFI_MODE_AP) ||
            (cur == WIFI_MODE_APP2P &&
             (mode == WIFI_MODE_AP || mode == WIFI_MODE_P2P || mode == WIFI_MODE_APP2P)))
    {
        DBG_APP_INF("%s: concurrent cur=%d + %d -> APP2P\n", __func__, cur, mode);
        wifidev->wifi_mode = WIFI_MODE_APP2P;
        aic_wifi_mode_set((int)WIFI_MODE_APP2P);
        return 0;
    }
#endif

#ifdef CONFIG_P2P_SUPPORT
    if (cur == WIFI_MODE_AP && mode == WIFI_MODE_P2P)
    {
        DBG_APP_ERR("%s: APP2P order fixed (P2P first, AP second): "
                    "stop AP before starting P2P\n", __func__);
        return -1;
    }
#endif

    DBG_APP_INF("%s: cur=%d target=%d, need exit first\n",
                __func__, cur, mode);
    return -1;
}

/**
 * @brief Register the WiFi private event callback
 * @param cb Event callback function pointer
 */
void aic_wifi_priv_event_register(wifi_priv_event_cb cb)
{
    priv_aic_wifi_event_cb = cb;
}

/* Register the common event extension callback (see m_ext_event_cb above).
 * Upper framework bridges (e.g. aic8800_rt_wlan_dev.c of RT-Thread rt_wlan)
 * register at init to convert SCAN_DONE / LEAVE / STA_DISCONNECT into events. */
void aic_wifi_ext_event_register(aic_wifi_event_cb cb)
{
    m_ext_event_cb = cb;
}

/**
 * @brief WiFi event callback dispatcher
 *
 * [PLATFORM] Log every enum the host actually emits to ease field triage: host
 * emitters are only 3 (P2P stop reuses the historic SCAN_RESULT_EVENT=0 value,
 * fhost_cntrl emits ASSOC_IND / DISASSOC_STA_IND, and this file's demo emits
 * WPA_STATE_EVENT); other enums have no host emitter and fall to default.
 * Association/disassociation logs at INF, wpa state transitions at VRB. All events
 * are still dispatched via m_ext_event_cb, so bridge consumers are unaffected.
 *
 * @param enEvent Event type
 * @param enData Event data
 */
void aic_wifi_event_callback(AIC_WIFI_EVENT enEvent, aic_wifi_event_data *enData)
{
    switch (enEvent)
    {
    case SCAN_RESULT_EVENT: /* P2P stop path reuses the historic 0 value, no payload */
        DBG_APP_INF("event: SCAN_RESULT(0)\n");
        break;
    case ASSOC_IND_EVENT:
        if (enData)
        {
            DBG_APP_INF("event: ASSOC_IND mac=%02x:%02x:%02x:%02x:%02x:%02x\n",
                        enData->data.auth_deauth_data.reserved[0],
                        enData->data.auth_deauth_data.reserved[1],
                        enData->data.auth_deauth_data.reserved[2],
                        enData->data.auth_deauth_data.reserved[3],
                        enData->data.auth_deauth_data.reserved[4],
                        enData->data.auth_deauth_data.reserved[5]);
        }
        break;
    case DISASSOC_STA_IND_EVENT:
        if (enData)
        {
            DBG_APP_INF("event: DISASSOC_STA_IND mac=%02x:%02x:%02x:%02x:%02x:%02x\n",
                        enData->data.auth_deauth_data.reserved[0],
                        enData->data.auth_deauth_data.reserved[1],
                        enData->data.auth_deauth_data.reserved[2],
                        enData->data.auth_deauth_data.reserved[3],
                        enData->data.auth_deauth_data.reserved[4],
                        enData->data.auth_deauth_data.reserved[5]);
        }
        break;
    case WPA_STATE_EVENT:
        if (enData)
        {
            DBG_APP_VRB("event: WPA_STATE old=%d new=%d reason=%d\n",
                        (int)enData->data.auth_deauth_data.reserved[0],
                        (int)enData->data.auth_deauth_data.reserved[1],
                        (int)enData->data.auth_deauth_data.reserved[2]);
        }
        break;
    default:
        DBG_APP_VRB("event: %d (no host emitter)\n", (int)enEvent);
        break;
    }

    if (m_ext_event_cb)
    {
        m_ext_event_cb(enEvent, enData);
    }
}

/**
 * @brief CLI command response callback; results are returned via the AT interface
 * @param rsp Command response string
 */
static void aicwf_CliCmdCb(char *rsp)
{
    aicwf_ATRESP(0, 1, 0, rsp);
}

/**
 * @brief [PLATFORM] host event bus outlet hook
 *
 * Whoever implements it registers it: host no longer hard-codes the platform's
 * aic_wifi_event_callback (zero platform symbols in the host library); platform
 * registers after aic_wifi_init success, unregisters before aic_wifi_deinit.
 *
 * @param on 1 = register the demo outlet, 0 = unregister
 */
static void wifi_port_event_bus_hook(int on)
{
    aic_wifi_event_register(on ? aic_wifi_event_callback : NULL);
}

/**
 * @brief WiFi driver init task entry
 *
 * The task drives WiFi driver lifecycle management via a semaphore, supporting:
 * - AIC_DRIVER_REBOOT_PU/OPEN: power-cycle and initialize WiFi
 * - AIC_DIRVER_REBOOT_PD/CLOSE: power down and deinitialize WiFi
 * - AIC_DRIVER_REBOOT_ADP/RESET: full reset flow in adapter test mode
 *
 * @param argv Task argument (unused)
 */
static void aicwf_wifi_init_task(void *argv)
{
    unsigned char fwtype = aicwf_get_wifi_fw_type();
    unsigned char need_start = 0;
    struct aic_wifi_dev *wifidev = &aicwf_wifi_dev;

    wifi_set_default_mode();

    DBG_APP_INF("wifi_mode: %d\n", wifidev->wifi_mode);

    aic_cli_set_cb(aicwf_CliCmdCb);
    while (1)
    {
        aicwf_rtos_semaphore_wait(wifidev->wifi_task_sem, AIC_RTOS_WAIT_FOREVER);
        DBG_APP_INF("wifi_drive_op: %d\n", wifidev->wifi_drive_op);

        switch (wifidev->wifi_drive_op)
        {
        case AIC_DRIVER_REBOOT_PU:
        {
            aicwf_chip_reset();
            if (aicwf_bus_reset())
                break;
            need_start = wifi_auto_start;
        }
        case AIC_DRIVER_REBOOT_OPEN:
            aic_wifi_init(wifidev->wifi_mode, NULL);
            wifi_port_event_bus_hook(1); /* attach the event outlet with init */
            /* After WiFi bring-up succeeds, start BT host alongside (unified
             * entry, picks NIMBLE/BLUEDROID via AIC_BT_HOST; reverse-synced 2026-10-21) */
            if (wifidev->g_wifi_init)
            {
                (void)aic_bt_host_start();
            }
            if ((need_start) && (wifidev->g_wifi_init))
            {
                wifidev->wifi_init_status = wifidev->g_wifi_init;
                wifi_bss_st = 0;
                if (wifidev->wifi_mode == WIFI_MODE_AP)
                {
                    app_wlan_bss_config(1);
                }
                need_start = 0;
            }
            else if (!wifidev->g_wifi_init)
            {
                aicwf_driver_unexcepted(0x08);
            }
            break;

        case AIC_DRIVER_REBOOT_CLOSE:
        case AIC_DIRVER_REBOOT_PD:
            /* [BUGFIX] The BT host must be stopped before the bus is deinitialized
             * (common backport from D126FCR): nimble's ble_hs_stop sends HCI
             * commands over the bus mailbox, which are unreachable once the chip is
             * powered down (observed CPU Exception NO.1, mepc=0). */
            (void)aic_bt_host_stop();
            if (wifidev->wifi_drive_op == AIC_DIRVER_REBOOT_PD)
            {
                aicwf_bus_predeinit();
                aicwf_platform_pwr_wifi_pin_disable();
            }
            wifi_port_event_bus_hook(0); /* remove the event outlet before deinit */
            aic_wifi_deinit(wifidev->wifi_mode);
            /* deinit stops everything; reset the mode to UNKNOWN */
            wifidev->wifi_mode = WIFI_MODE_UNKNOWN;
            need_start = 0;
            break;

        case AIC_DRIVER_REBOOT_ADP:
            aic_set_adap_test(1);
        /* fall through: ADP does not trigger the fwlog switch */
        case AIC_DRIVER_REBOOT_FWLOG:
            /* [DC/DW FW log] One-shot switch: set only by "shut 7" (FWLOG); once set it
             * survives the RESET power cycle, the next set_stack_start carries
             * fwtrace_redir=1 and the FW CFG_PRINT 0x13 passthrough stays enabled until
             * the next reload (only DC/DW consume this switch). */
            if (wifidev->wifi_drive_op == AIC_DRIVER_REBOOT_FWLOG)
            {
                aic_set_fwlog_test(1);
            }
        /* fall through */
        case AIC_DRIVER_REBOOT_RESET:
        {
            /* Save pre-reset mode: deinit cleans with it, init picks firmware (RFTEST) */
            AIC_WIFI_MODE restore_mode = wifidev->wifi_mode;
            /* [BUGFIX] Stop the BT host before the bus power-down (same reason as
             * the REBOOT_PD branch above). */
            (void)aic_bt_host_stop(); /* stop BT host alongside (reverse-synced 2026-10-21) */
            aicwf_bus_predeinit();
            aicwf_platform_pwr_wifi_pin_disable();
            wifi_port_event_bus_hook(0); /* remove the event outlet before deinit */
            aic_wifi_deinit(restore_mode);
            aicwf_chip_reset();
            if (!aicwf_bus_reset())
            {
                if (aic_wifi_init(restore_mode, NULL) >= 0)
                {
                    wifi_port_event_bus_hook(1); /* attach the event outlet with init */
                    wifidev->wifi_init_status = wifidev->g_wifi_init;
                    wifi_bss_st = 0;
                    /* Restart BT host alongside after reset recovery (sync 2026-10-21) */
                    if (wifidev->g_wifi_init)
                    {
                        (void)aic_bt_host_start();
                    }
                    /* Only AP is auto-restored (same mode passes wifi_switch_mode);
                       STA restore only resets scan channels; upper layer reconnects */
                    if (restore_mode == WIFI_MODE_AP)
                    {
                        app_wlan_bss_config(1);
                    }
                    else if (restore_mode == WIFI_MODE_STA)
                    {
                        app_wlan_scan_channels_config(NULL);
                    }
                }
                else if (!wifidev->g_wifi_init)
                {
                    aicwf_driver_unexcepted(0x08);
                }
            }
        }
        break;

        default:
            break;
        }

        wifidev->wifi_drive_op = 0;
        aic_set_adap_test(0);
        aic_set_fwlog_test(0);
        wifidev->wifi_init_status = wifidev->g_wifi_init;

        if (!wifidev->g_wifi_init)
            wifi_bss_st = 0xff;
    }
}

/* wpa_supplicant wpa_states enum values ([BUGFIX] reset common backport: strictly
 * match host thirdparty src/common/defs.h::enum wpa_states, including WPA_INACTIVE;
 * a missing entry shifts everything after ASSOCIATED by 1, so the COMPLETED check
 * landed on GROUP_HANDSHAKE) */
#define WPA_STATE_DISCONNECTED       0
#define WPA_STATE_INTERFACE_DISABLED 1
#define WPA_STATE_INACTIVE           2
#define WPA_STATE_SCANNING           3
#define WPA_STATE_AUTHENTICATING     4
#define WPA_STATE_ASSOCIATING        5
#define WPA_STATE_ASSOCIATED         6
#define WPA_STATE_4WAY_HANDSHAKE     7
#define WPA_STATE_GROUP_HANDSHAKE    8
#define WPA_STATE_COMPLETED          9

/**
 * @brief [PLATFORM] wpa state old/new notification demo (separate callback set)
 *
 * Host-side wpas_notify_state_changed passes the raw state pair on every
 * transition (no business logic); this function builds a WPA_STATE_EVENT from
 * the old/new combo and dispatches it via aic_wifi_event_callback (consumed by
 * m_ext_event_cb bridges/apps); data.auth_deauth_data.reserved[0]=old_state,
 * [1]=new_state. Independent of the old fhost_mac_status_get_callback mechanism.
 * Registered via aic_wifi_wpa_state_notify_cb_set() (see wifi_driver_init).
 */
static void wifi_port_wpa_state_notify_demo_cb(int old_state, int new_state, int reason)
{
    aic_wifi_event_data data;

    /* Combo examples: entering COMPLETED = connected; falling back from an associated
     * state = disconnected. Apps/bridges may add combos (e.g. 4WAY_HANDSHAKE = key
     * negotiation). reason only matters on disconnect (802.11 code; host-initiated = 3) */
    if (new_state == WPA_STATE_COMPLETED && old_state != WPA_STATE_COMPLETED)
    {
        DBG_APP_INF("[PLATFORM] wpa state: connected (old=%d new=%d)\n", old_state, new_state);
    }
    else if (old_state >= WPA_STATE_ASSOCIATED && new_state < WPA_STATE_ASSOCIATED)
    {
        DBG_APP_INF("[PLATFORM] wpa state: disconnected (old=%d new=%d reason=%d)\n",
                    old_state, new_state, reason);
    }

    memset(&data, 0, sizeof(data));
    data.data.auth_deauth_data.reserved[0] = (unsigned int)old_state;
    data.data.auth_deauth_data.reserved[1] = (unsigned int)new_state;
    data.data.auth_deauth_data.reserved[2] = (unsigned int)reason;
    aic_wifi_event_callback(WPA_STATE_EVENT, &data);
}

/**
 * @brief Initialize the WiFi driver
 *
 * Create the WiFi init semaphore and the driver management task.
 * After task creation, wifi_driver_action() triggers the startup operation.
 */
void wifi_driver_init(void)
{
    int ret = 0;
    struct aic_wifi_dev *wifidev = &aicwf_wifi_dev;

    DBG_APP_INF("%s\n", __func__);

    /* [PLATFORM] Register the wpa old/new passthrough demo callback (separate, optional) */
    aic_wifi_wpa_state_notify_cb_set(wifi_port_wpa_state_notify_demo_cb);


    ret = aicwf_rtos_semaphore_create_only(&wifidev->wifi_task_sem, "wifi_init_sem", 1, 0);
    if (ret)
    {
        DBG_APP_ERR("wifi task sem create fail\n");
    }

    ret = aicwf_rtos_task_create_only(aicwf_wifi_init_task, "aicwf_wifi_init_task", 0,
                                      rwnx_wifi_stack_size, NULL, rwnx_wifi_priority, &wifidev->wifi_task_init_hdl);

    if (ret || (wifidev->wifi_task_init_hdl == NULL))
    {
        DBG_APP_ERR("wifi task init create fail\n");
    }

    wifi_driver_action(0x01);
    return;
}

/**
 * @brief Trigger a WiFi driver operation
 *
 * Signal the WiFi init task to trigger the specified driver operation.
 * Operation codes:
 * - 0x01: power-cycle and open
 * - 0x02: power down and close
 * - 0x03: full reset
 * - others: custom operations
 *
 * @param act Driver operation code
 */
void wifi_driver_action(unsigned int act)
{
    struct aic_wifi_dev *wifidev = &aicwf_wifi_dev;
    if (aicwf_rtos_semaphore_get_count(wifidev->wifi_task_sem) != 0)
    {
        DBG_APP_INF("r u creazy?\n");
        return;
    }

    wifidev->wifi_drive_op = act;
    aicwf_rtos_semaphore_signal(wifidev->wifi_task_sem, 0);
}
