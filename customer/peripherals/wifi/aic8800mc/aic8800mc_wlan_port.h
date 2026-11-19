/*
 * SPDX-FileCopyrightText: 2019-2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef __AIC8800MC_WLAN_PORT_H__
#define __AIC8800MC_WLAN_PORT_H__

#include <rtthread.h>
#ifdef RT_USING_WIFI
    #include <wlan_mgnt.h>
#endif

int aic8800mc_wlan_init(void);
/* Driver-private SN read/write interface, used only by this driver's configuration
   commands; it is not a public WLAN component API. */
int aic8800mc_wlan_set_sn(const rt_uint8_t *sn, rt_uint8_t sn_len);
int aic8800mc_wlan_get_sn(rt_uint8_t *sn, rt_uint8_t *sn_len);
void aic8800mc_wlan_report_event(rt_wlan_dev_event_t event, void *buff, int len);
void aic8800mc_wlan_report_connect(void);
void aic8800mc_wlan_report_disconnect(void);
void aic8800mc_wlan_report_connect_fail(void);
void aic8800mc_wlan_report_scan_done(void);
void aic8800mc_wlan_report_scan_result(struct rt_wlan_info *info);
void aic8800mc_wlan_report_ap_start(void);
void aic8800mc_wlan_report_ap_stop(void);
void aic8800mc_wlan_report_ap_assoc(rt_uint8_t mac[]);
void aic8800mc_wlan_report_ap_disassoc(rt_uint8_t mac[]);
void aic8800mc_wlan_rx_data(void *buff, int len);
/* Request the firmware to bridge AP data to the host (direct mode). */
void aic8800mc_wlan_ap_started(void);

#endif
