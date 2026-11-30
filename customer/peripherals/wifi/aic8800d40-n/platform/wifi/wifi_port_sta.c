/*
 * Copyright (C) 2018-2024 AICSemi Ltd.
 *
 * All Rights Reserved
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * WiFi STA mode platform functions.
 */

#include "wifi_port_priv.h"
#include "wifi_api.h"
#include "netif_api.h"
#include "aic_log.h"
#include <string.h>
#include "netif_port.h"
#define STA_DHCP_POLL_INTERVAL_MS 10
#define STA_DHCP_TIMEOUT_MS (10000/STA_DHCP_POLL_INTERVAL_MS)

/**
 * @brief Get the DHCP-assigned IP address in STA mode
 * @return 32-bit IP address (network byte order)
 */
uint32_t app_wlan_sta_get_ip(void)
{
    uint32_t ip = 0;
    aicwf_net_if_get_ip(NULL, &ip, NULL, NULL);
    DBG_APP_INF("%s:%d:%d:%d:%d\n", __func__,
                ((uint8_t *)&ip)[3], ((uint8_t *)&ip)[2], ((uint8_t *)&ip)[1], ((uint8_t *)&ip)[0]);

    return ip;
}

/**
 * @brief Authentication mode enum → AT output string
 */
static const char *app_wlan_auth_mode_str(aic_wifi_auth_mode_e mode)
{
    switch (mode)
    {
    case AIC_WIFI_AUTH_NONE:
        return "NONE";
    case AIC_WIFI_AUTH_WEP:
        return "WEP";
    case AIC_WIFI_AUTH_WPA_PSK:
        return "WPA-PSK";
    case AIC_WIFI_AUTH_WPA2_PSK:
        return "WPA2-PSK";
    case AIC_WIFI_AUTH_WPA3_SAE:
        return "WPA3-SAE";
    case AIC_WIFI_AUTH_WPA2_WPA3:
        return "WPA2/WPA3";
    default:
        return "OTHER";
    }
}

/**
 * @brief Show the WiFi scan results
 *
 * Gets the scan results, sorts them by RSSI in descending order and outputs them over the AT interface.
 *
 * @return Number of APs found
 */
uint8_t app_wlan_sta_show_scan_res(void)
{
    wifi_ap_list_t aplist;
    uint16_t apcnt;
    char rsp[128] = {0};
    uint8_t index[MAX_AP_COUNT];
    int i, j;
    uint8_t rs1, rs2, tmp;

    aic_wifi_getscan(&aplist);

    if (aplist.ap_count == 0)
    {
        aicwf_ATRESP(g_athandle, 1, 0, "+NONE");
        return 0;
    }

    for (i = 0; i < aplist.ap_count; i++)
    {
        index[i] = i;
    }

    for (i = 0; i < aplist.ap_count - 1; i++)
    {
        for (j = 0; j < (aplist.ap_count - 1 - i); j++)
        {
            rs1 = aplist.ap_info[index[j]].rssi;
            rs2 = aplist.ap_info[index[j + 1]].rssi;

            if (rs1 < rs2)
            {
                tmp = index[j];
                index[j] = index[j + 1];
                index[j + 1] = tmp;
            }
        }
    }

    for (apcnt = 0; apcnt < aplist.ap_count; apcnt++)
    {
        memset(rsp, 0, 128);
        /* SSID goes last: it may contain spaces, and putting LEN/AUTH before it keeps parsing intact;
         * SSID_LEN=0 means a hidden AP (the SSID field is a placeholder) */
        sprintf(rsp, "[%d]:rssi=%3d dBm CH=%3d BSSID=%02x:%02x:%02x:%02x:%02x:%02x AUTH=%s SSID_LEN=%d SSID=%s",
                apcnt + 1, (int8_t)(aplist.ap_info[index[apcnt]].rssi), aic_wifi_phy_channel_to_freq(0, aplist.ap_info[index[apcnt]].channel),
                aplist.ap_info[index[apcnt]].bssid[0], aplist.ap_info[index[apcnt]].bssid[1],
                aplist.ap_info[index[apcnt]].bssid[2], aplist.ap_info[index[apcnt]].bssid[3],
                aplist.ap_info[index[apcnt]].bssid[4], aplist.ap_info[index[apcnt]].bssid[5],
                app_wlan_auth_mode_str((aic_wifi_auth_mode_e)aplist.ap_info[index[apcnt]].auth_mode),
                aplist.ap_info[index[apcnt]].ssid_len,
                (char *)aplist.ap_info[index[apcnt]].ssid);
        aicwf_ATRESP(g_athandle, 1, 0, rsp);
    }

    return aplist.ap_count;
}

/**
 * @brief STA connection status callback
 *
 * Prints the corresponding log message for the connection status.
 *
 * @param st Current STA status (connected/disconnected/other)
 */
static void aicwf_app_wlan_sta_status_cb(aic_wifi_mac_status_e st)
{
    if (WIFI_STA_STATUS_DISCONNECTED == st)
    {
        /* [PLATFORM] A passive disconnect means only the link is down; keep the STA/APSTA role mode.
         * WPA/VIF are still alive and are cleaned up by an explicit sta stop or the stop before reconnect,
         * avoiding a downgraded mode with leftover control-plane resources that makes stop be gated out. */
        DBG_APP_INF("AIC-STA: disconn\n");
    }
    else if (WIFI_STA_STATUS_CONNECTED == st)
    {
        DBG_APP_INF("AIC-STA: conn\n");
    }
    else
    {
        DBG_APP_INF("AIC-STA: other\n");
    }
}

/**
 * @brief Start the WiFi connection in STA mode
 *
 * Starts the STA connection and, once connected, starts DHCP to obtain an IP address.
 * Waits for DHCP completion by polling, with a timeout of about 10 seconds.
 * Returns success if DHCP completes before the timeout, otherwise returns failure.
 *
 * @param ssid       SSID of the AP
 * @param pw         Passphrase of the AP
 * @param timeout_ms Connection timeout (milliseconds)
 * @return >=0 on success (DHCP done), <0 on failure
 */
int app_wlan_sta_start(uint8_t *ssid, uint8_t *pw, int timeout_ms)
{
    int ret  = 0;
    int dhcp_timeout = STA_DHCP_TIMEOUT_MS;

    /* [BUGFIX] (reset common backport) Ready gate: reject inside the reset/close
     * window so start cannot race with teardown */
    if (!wifi_driver_op_allow(__func__))
    {
        return -1;
    }

#ifdef AIC8800_USE_RT_WLAN
    DBG_APP_ERR("%s: use rt_wlan connect; the legacy DHCP path has no registered lwIP netif\n", __func__);
    return -1;
#endif

    SetWifiConfigFlag(1);

    /* A second STA join cannot be performed safely while APSTA is active:
     * rejecting it preserves both the current STA connection and SoftAP. */
    if (aicwf_wifi_dev.wifi_mode == WIFI_MODE_APSTA)
    {
        DBG_APP_ERR("%s: disconnect STA before reconnecting in APSTA mode\n", __func__);
        return -1;
    }

    /* [PLATFORM] Calling start again in STA mode means reconnect: run a full stop first
     * to clean up the old WPA/VIF, DHCP/netif and shared tasks uniformly, then re-enter STA mode.
     * The host VIF_UNKNOWN->VIF_STA reset remains only as a low-level fallback. */
    if (aicwf_wifi_dev.wifi_mode == WIFI_MODE_STA)
    {
        DBG_APP_INF("%s: restart STA, stop previous instance first\n", __func__);
        ret = app_wlan_sta_stop();
        if (ret)
        {
            DBG_APP_ERR("%s: stop previous STA fail, %d\n", __func__, ret);
            return ret;
        }
    }

    /* Mode mutual exclusion: rejected while in another mode; stop back to UNKNOWN first */
    if (wifi_switch_mode(WIFI_MODE_STA) < 0)
    {
        DBG_APP_ERR("%s: need exit current mode first\n", __func__);
        return -1;
    }

    /* stop unregisters the old callback, so it must be re-registered after the reconnect cleanup completes. */
    /* [PLATFORM] Connection result notification paths (host behavior, the platform need not distinguish):
     * - PSK/WPA/SAE: after FW port authorization succeeds, both channels are notified (in set_supp_port),
     *   and the data plane is already usable when the event arrives;
     * - open/static WEP (WEP-flagged connection) and legacy WPA-NONE: there is no eapol authorization
     *   flow, the host notifies both channels directly in set_operstate(1), without sending a port authorization
     *   command (networks of this kind had no authorization command before f16fd45 either, same behavior). */
    aic_wifi_sta_status_cb_set(aicwf_app_wlan_sta_status_cb);
    ret = aic_wifi_start_sta(ssid, pw, timeout_ms);
    if (ret >= 0)
    {
        /* switch_mode may have set APSTA; do not overwrite the combined value */
        if (aicwf_wifi_dev.wifi_mode != WIFI_MODE_APSTA)
            aicwf_wifi_dev.wifi_mode = WIFI_MODE_STA;
        aicwf_netif_mode_switch(1);

        DBG_APP_INF("%s: start dhcp\n", __func__);
        ret = -10;
        while (dhcp_timeout--)
        {
            if (aicwf_net_if_dhcp_done(0))
            {
                ret = 0;
                net_if_t sta_net_if = net_if_find_from_wifi_idx(0);
                if (sta_net_if)
                    aicwf_net_if_set_default(sta_net_if);
                app_wlan_sta_get_ip();
                break;
            }
            aicwf_rtos_msleep(STA_DHCP_POLL_INTERVAL_MS);
        }

        if (dhcp_timeout)
        {
            DBG_APP_INF("%s: dhcp finish\n", __func__);
        }
        else
        {
            DBG_APP_WRN("%s: dhcp timeout\n", __func__);
        }
    }
    else
    {
        DBG_APP_ERR("%s: start sta fail %d\n", __func__, ret);
    }

    if (ret < 0)
    {
        aic_wifi_stop_sta();
        /* start failure rollback: in the concurrent case restore the peer role (AP), single mode back to UNKNOWN,
         * avoiding an inconsistent state where SoftAP is alive but the mode still says APSTA */
        if (aicwf_wifi_dev.wifi_mode == WIFI_MODE_APSTA)
            aicwf_wifi_dev.wifi_mode = WIFI_MODE_AP;
        else
            aicwf_wifi_dev.wifi_mode = WIFI_MODE_UNKNOWN;
        aic_wifi_mode_set((int)aicwf_wifi_dev.wifi_mode);
    }

    return ret;
}

/**
 * @brief Stop the WiFi connection in STA mode
 * @return 0=success, non-zero=failure
 */
int app_wlan_sta_stop(void)
{
    int ret = 0;
    AIC_WIFI_MODE prev_mode = aicwf_wifi_dev.wifi_mode;

    /* [PLATFORM] UNKNOWN may be a start-failure rollback or a leftover state;
     * still hand it to the host for idempotent cleanup of the STA VIF. Pure AP/P2P modes need no STA stop. */
    if (prev_mode != WIFI_MODE_STA &&
            prev_mode != WIFI_MODE_APSTA &&
            prev_mode != WIFI_MODE_UNKNOWN)
    {
        return 0;
    }

    /* [BUGFIX] (reset common backport) Reject inside the reset/close window
     * (avoids hanging on an ack from a stopped driver) */
    if (!wifi_driver_op_allow(__func__))
    {
        return -1;
    }

    ret = aic_wifi_stop_sta();
    if (ret == 0)
    {
        /* stop succeeded; restore the remaining peer mode (STA stopped in APSTA -> AP) */
        if (prev_mode == WIFI_MODE_APSTA)
            aicwf_wifi_dev.wifi_mode = WIFI_MODE_AP;
        else if (prev_mode == WIFI_MODE_STA)
            aicwf_wifi_dev.wifi_mode = WIFI_MODE_UNKNOWN;
        aic_wifi_mode_set((int)aicwf_wifi_dev.wifi_mode);
    }
    else
    {
        DBG_APP_ERR("%s: fail, %d\n", __func__, ret);
    }

    return ret;
}

/**
 * @brief Start a WiFi scan
 * @return >=0 on success, -1=WiFi not initialized
 */
int app_wlan_scan_start(void)
{
    int ret = -1;
    struct aic_wifi_dev *wifidev = &aicwf_wifi_dev;
    /* [BUGFIX] (reset common backport) Ready gate: g_wifi_init cannot cover the
     * teardown window, so use the combined gate */
    if (!wifi_driver_op_allow(__func__))
    {
        return -1;
    }
    if (wifidev->g_wifi_init)
    {
        ret = aic_wifi_scan();
    }
    return ret;
}
