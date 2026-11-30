/*
 * Copyright (C) 2018-2024 AICSemi Ltd.
 *
 * All Rights Reserved
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * WiFi P2P platform functions.
 */

#ifdef CONFIG_P2P_SUPPORT

#include "wifi_port_priv.h"
#include "wifi_api.h"
#include "aic_log.h"
#include <string.h>

#define AP_SSID_DFT  "BTD-AP"
#define AP_PASS_DFT  "12345678"

struct aic_p2p_cfg aic_wifi_p2p_cfg =
{
    .enable_acs = 1,
    .band = 0,
    .channel = 6,
    .type = WIFI_AP_MODE_2G4,
    .enable_acs = 1,
    .enable_he = 1,
    .aic_p2p_ssid = {
        .array = AP_SSID_DFT,
        .length = sizeof(AP_SSID_DFT) - 1,
    },
    .aic_ap_passwd = {
        .array = AP_PASS_DFT,
        .length = sizeof(AP_PASS_DFT) - 1,
    },
    .p2p_dev_name = AP_PASS_DFT,
};

/**
 * @brief Start P2P (WiFi Direct)
 *
 * Configure the P2P device name, SSID and password, then start the P2P GO (Group Owner).
 * NULL arguments leave the corresponding existing configuration unchanged.
 *
 * @param dev_name P2P device name (optional; NULL keeps the old value)
 * @param ssid     P2P group SSID (optional; NULL keeps the old value)
 * @param passwd   P2P group passphrase (optional; NULL keeps the old value)
 * @return >=0 on success, <0 on failure
 */
int app_wlan_p2p_start(const char *dev_name, const char *ssid, const char *passwd)
{
    int ret;

    if (dev_name)
    {
        memset(aic_wifi_p2p_cfg.p2p_dev_name, 0, sizeof(aic_wifi_p2p_cfg.p2p_dev_name));
        strncpy((char *)aic_wifi_p2p_cfg.p2p_dev_name, dev_name, sizeof(aic_wifi_p2p_cfg.p2p_dev_name) - 1);
    }
    if (ssid)
    {
        size_t ssid_len = strlen(ssid);
        if (ssid_len > sizeof(aic_wifi_p2p_cfg.aic_p2p_ssid.array))
            return -1;
        memset(aic_wifi_p2p_cfg.aic_p2p_ssid.array, 0, sizeof(aic_wifi_p2p_cfg.aic_p2p_ssid.array));
        memcpy(aic_wifi_p2p_cfg.aic_p2p_ssid.array, ssid, ssid_len);
        aic_wifi_p2p_cfg.aic_p2p_ssid.length = (uint8_t)ssid_len;
    }
    if (passwd)
    {
        memset(aic_wifi_p2p_cfg.aic_ap_passwd.array, 0, sizeof(aic_wifi_p2p_cfg.aic_ap_passwd.array));
        strncpy((char *)aic_wifi_p2p_cfg.aic_ap_passwd.array, passwd, sizeof(aic_wifi_p2p_cfg.aic_ap_passwd.array) - 1);
        aic_wifi_p2p_cfg.aic_ap_passwd.length = strlen((char *)aic_wifi_p2p_cfg.aic_ap_passwd.array);
    }

    if (wifi_switch_mode(WIFI_MODE_P2P) < 0)
    {
        DBG_APP_ERR("%s: need exit current mode first\n", __func__);
        return -1;
    }

    ret = aic_wifi_start_p2p(&aic_wifi_p2p_cfg);

    if (ret >= 0)
    {
        /* switch_mode may already have set APP2P; do not overwrite the combined mode */
        if (aicwf_wifi_dev.wifi_mode != WIFI_MODE_APP2P)
            aicwf_wifi_dev.wifi_mode = WIFI_MODE_P2P;
    }
    else
    {
        /* start failed: first clean up the half-started state (when wlan_start_p2p succeeds but
         * GROUP_ADD fails, p2p_started=1 and the wpa iface/netif/dhcp must be reclaimed via stop), then roll back the mode */
        aic_wifi_stop_p2p();
        if (aicwf_wifi_dev.wifi_mode == WIFI_MODE_APP2P)
            aicwf_wifi_dev.wifi_mode = WIFI_MODE_AP;
        else
            aicwf_wifi_dev.wifi_mode = WIFI_MODE_UNKNOWN;
        aic_wifi_mode_set((int)aicwf_wifi_dev.wifi_mode);
    }

    return ret;
}

/**
 * @brief Stop P2P
 * @return return value of aic_wifi_stop_p2p()
 */
int app_wlan_p2p_stop(void)
{
    int ret = 0;

    /* Idempotent: nothing to stop when not in a P2P-related mode */
    if (aicwf_wifi_dev.wifi_mode != WIFI_MODE_P2P &&
            aicwf_wifi_dev.wifi_mode != WIFI_MODE_APP2P)
    {
        return 0;
    }

    /* [BUGFIX] (reset common backport) Reject inside the reset/close window
     * (avoids hanging on an ack from a stopped driver) */
    if (!wifi_driver_op_allow(__func__))
    {
        return -1;
    }

    ret = aic_wifi_stop_p2p();
    if (ret == 0)
    {
        /* stop succeeded: restore the remaining peer mode (P2P stopped in APP2P -> AP) */
        if (aicwf_wifi_dev.wifi_mode == WIFI_MODE_APP2P)
            aicwf_wifi_dev.wifi_mode = WIFI_MODE_AP;
        else
            aicwf_wifi_dev.wifi_mode = WIFI_MODE_UNKNOWN;
        aic_wifi_mode_set((int)aicwf_wifi_dev.wifi_mode);
    }

    return ret;
}

#endif /* CONFIG_P2P_SUPPORT */
