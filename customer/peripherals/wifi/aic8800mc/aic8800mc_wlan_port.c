/*
 * SPDX-FileCopyrightText: 2019-2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <rtthread.h>
#include <wlan_dev.h>
#include <wlan_mgnt.h>
#include <wlan_prot.h>
#include <wlan_cfg.h>
#include <rtdbg.h>
#include "wifi_if.h"
#include "rwnx_defs.h"
#include "rwnx_platform.h"
#include "rwnx_main.h"
#include "rwnx_msg_tx.h"
#include "aicwf_sdio.h"
#include "osal_debug.h"
#include "netal_service.h"

#define AIC8800MC_DEV_NAME  "wifi_aic8800mc"
#define WLAN_DEV_NAME "wlan0"
extern struct rwnx_plat *g_rwnx_plat;

static struct rt_wlan_device aic8800mc_wlan_dev;
static struct rt_wlan_device aic8800mc_wlan_dev_ap;
static rt_wlan_mode_t aic8800mc_wlan_mode = RT_WLAN_NONE;
static struct rt_wlan_device *aic8800mc_wlan_ap_dev = RT_NULL;

static struct rt_device wifi_device;

#define AIC8800MC_AP_MODE_STACK_SIZE  1024

static struct rt_semaphore aic8800mc_ap_mode_sem;
static struct rt_thread aic8800mc_ap_mode_thread;
static rt_uint8_t aic8800mc_ap_mode_stack[AIC8800MC_AP_MODE_STACK_SIZE] __attribute__((aligned(8)));
static rt_bool_t aic8800mc_ap_mode_ready = RT_FALSE;

static void aic8800mc_ap_mode_thread_entry(void *parameter)
{
    (void)parameter;

    while (1)
    {
        struct fhcustmsg_change_ap_mode_cfm cfm;
        struct rwnx_hw *rwnx_hw;
        int ret = -1;
        int i;

        if (rt_sem_take(&aic8800mc_ap_mode_sem, RT_WAITING_FOREVER) != RT_EOK)
        {
            continue;
        }

        if ((g_rwnx_plat == RT_NULL) || (g_rwnx_plat->sdiodev == RT_NULL))
        {
            continue;
        }

        rwnx_hw = g_rwnx_plat->sdiodev->rwnx_hw;
        if (rwnx_hw == RT_NULL)
        {
            continue;
        }

        /* The firmware toggles between CONFIG and DIRECT mode on each request.
         * CONFIG keeps the AP network stack inside the chip, DIRECT bridges the
         * AP data to the host, which is what the WLAN framework expects. */
        for (i = 0; i < 2; i++)
        {
            rt_memset(&cfm, 0, sizeof(cfm));
            ret = rwnx_send_fhcustmsg_change_ap_mode_req(rwnx_hw, &cfm);
            if ((ret == 0) && (cfm.status == AIC_AP_MODE_DIRECT))
            {
                LOG_I("softap data path: direct to host\n");
                break;
            }
        }

        if (i == 2)
        {
            LOG_E("softap failed to set direct data path, status=%d ret=%d\n", cfm.status, ret);
        }
    }
}

static void aic8800mc_ap_mode_thread_init(void)
{
    if (aic8800mc_ap_mode_ready)
    {
        return;
    }

    rt_sem_init(&aic8800mc_ap_mode_sem, "aic_apmd", 0, RT_IPC_FLAG_FIFO);
    rt_thread_init(&aic8800mc_ap_mode_thread, "aic_apmd",
                   aic8800mc_ap_mode_thread_entry, RT_NULL,
                   aic8800mc_ap_mode_stack, sizeof(aic8800mc_ap_mode_stack),
                   20, 10);
    rt_thread_startup(&aic8800mc_ap_mode_thread);
    aic8800mc_ap_mode_ready = RT_TRUE;
}

/* Called from the AP START indication (RX context). The command itself has to
 * be sent from a thread, otherwise the command manager deadlocks on the SDIO
 * RX context. */
void aic8800mc_wlan_ap_started(void)
{
    aic8800mc_ap_mode_thread_init();
    rt_sem_release(&aic8800mc_ap_mode_sem);
}

static rt_err_t aic8800mc_wlan_dev_init(struct rt_wlan_device *wlan)
{
    LOG_E("aic8800mc wlan init\n");
    wifi_open();
    return RT_EOK;
}
static rt_err_t aic8800mc_wlan_dev_mode(struct rt_wlan_device *wlan, rt_wlan_mode_t mode)
{
    LOG_E("aic8800mc wlan set mode: %d\n", mode);

    /* Remember which device currently owns the AP role so AP events and RX
     * data can be delivered to the matching rt_wlan_device (wlan0 or wlan1). */
    if (mode == RT_WLAN_AP)
    {
        aic8800mc_wlan_ap_dev = wlan;
    }
    else if (wlan == aic8800mc_wlan_ap_dev)
    {
        aic8800mc_wlan_ap_dev = RT_NULL;
    }

    aic8800mc_wlan_mode = mode;
    return RT_EOK;
}

static rt_err_t aic8800mc_wlan_dev_scan(struct rt_wlan_device *wlan, struct rt_scan_info *scan_info)
{
    struct rwnx_hw *rwnx_hw;
    int ret;
    if (g_rwnx_plat == RT_NULL || g_rwnx_plat->sdiodev == RT_NULL)
    {
        LOG_E("aic8800mc not ready for scan\n");
        return -RT_ERROR;
    }

    rwnx_hw = g_rwnx_plat->sdiodev->rwnx_hw;
    if (rwnx_hw == RT_NULL)
    {
        LOG_E("rwnx_hw is NULL\n");
        return -RT_ERROR;
    }

    ret = rwnx_send_fhcustmsg_scan_req(rwnx_hw);
    if (ret)
    {
        LOG_E("scan req failed: %d\n", ret);
        return -RT_ERROR;
    }

    LOG_E("scan started\n");
    return RT_EOK;
}

static rt_err_t aic8800mc_wlan_dev_join(struct rt_wlan_device *wlan, struct rt_sta_info *sta_info)
{
    struct rwnx_hw *rwnx_hw;
    int ret;
    char ssid[RT_WLAN_SSID_MAX_LENGTH + 1] = {0};
    char password[RT_WLAN_PASSWORD_MAX_LENGTH + 1] = {0};

    if (g_rwnx_plat == RT_NULL || g_rwnx_plat->sdiodev == RT_NULL)
    {
        LOG_E("aic8800mc not ready for join\n");
        return -RT_ERROR;
    }

    rwnx_hw = g_rwnx_plat->sdiodev->rwnx_hw;
    if (rwnx_hw == RT_NULL)
    {
        LOG_E("rwnx_hw is NULL\n");
        return -RT_ERROR;
    }

    rt_memcpy(ssid, sta_info->ssid.val, sta_info->ssid.len);
    ssid[sta_info->ssid.len] = '\0';

    if (sta_info->key.len > 0)
    {
        rt_memcpy(password, sta_info->key.val, sta_info->key.len);
        password[sta_info->key.len] = '\0';
    }

    ret = rwnx_send_fhcustmsg_connect_req(rwnx_hw, ssid, password);
    if (ret)
    {
        LOG_E("connect req failed: %d\n", ret);
        return -RT_ERROR;
    }

    LOG_E("joining SSID: %s\n", ssid);
    return RT_EOK;
}

static rt_err_t aic8800mc_wlan_dev_softap(struct rt_wlan_device *wlan, struct rt_ap_info *ap_info)
{
    struct rwnx_hw *rwnx_hw;
    int ret;
    char ssid[RT_WLAN_SSID_MAX_LENGTH + 1] = {0};
    char password[RT_WLAN_PASSWORD_MAX_LENGTH + 1] = {0};

    if (g_rwnx_plat == RT_NULL || g_rwnx_plat->sdiodev == RT_NULL)
    {
        LOG_E("aic8800mc not ready for softap\n");
        return -RT_ERROR;
    }

    rwnx_hw = g_rwnx_plat->sdiodev->rwnx_hw;
    if (rwnx_hw == RT_NULL)
    {
        LOG_E("rwnx_hw is NULL\n");
        return -RT_ERROR;
    }

    if (ap_info->ssid.len == 0)
    {
        LOG_E("softap ssid is empty\n");
        return -RT_ERROR;
    }

    rt_memcpy(ssid, ap_info->ssid.val, ap_info->ssid.len);
    ssid[ap_info->ssid.len] = '\0';

    if (ap_info->key.len > 0)
    {
        rt_memcpy(password, ap_info->key.val, ap_info->key.len);
        password[ap_info->key.len] = '\0';
    }

    /* The firmware uses the configured MAC as the AP address, so make sure the
     * MAC applied to this AP device is (re)sent before starting the AP. */
    if (g_custom_msg_vnet.mac_addr[0] || g_custom_msg_vnet.mac_addr[1] ||
            g_custom_msg_vnet.mac_addr[2] || g_custom_msg_vnet.mac_addr[3] ||
            g_custom_msg_vnet.mac_addr[4] || g_custom_msg_vnet.mac_addr[5])
    {
        ret = rwnx_send_fhcustmsg_set_mac_addr_req(rwnx_hw, g_custom_msg_vnet.mac_addr);
        if (ret)
        {
            LOG_E("set mac before softap failed: %d\n", ret);
        }
    }

    /* AIC8800MC is 2.4G only, so band is always 0. */
    ret = rwnx_send_fhcustmsg_start_ap_req(rwnx_hw, ssid, password, 0);
    if (ret)
    {
        LOG_E("softap start failed: %d\n", ret);
        return -RT_ERROR;
    }

    LOG_I("softap starting, SSID: %s\n", ssid);
    return RT_EOK;
}

#ifdef AIC_ENABLE_P2P
static rt_err_t aic8800mc_wlan_dev_p2p_go_start(struct rt_wlan_device *wlan, struct rt_ap_info *ap_info)
{
    struct rwnx_hw *rwnx_hw;
    int ret;
    char ssid[RT_WLAN_SSID_MAX_LENGTH + 1] = {0};
    char password[RT_WLAN_PASSWORD_MAX_LENGTH + 1] = {0};

    if (g_rwnx_plat == RT_NULL || g_rwnx_plat->sdiodev == RT_NULL)
    {
        LOG_E("aic8800mc not ready for p2p\n");
        return -RT_ERROR;
    }

    rwnx_hw = g_rwnx_plat->sdiodev->rwnx_hw;
    if (rwnx_hw == RT_NULL)
    {
        LOG_E("rwnx_hw is NULL\n");
        return -RT_ERROR;
    }

    rt_memcpy(ssid, ap_info->ssid.val, ap_info->ssid.len);
    ssid[ap_info->ssid.len] = '\0';

    if (ap_info->key.len > 0)
    {
        rt_memcpy(password, ap_info->key.val, ap_info->key.len);
        password[ap_info->key.len] = '\0';
    }

    ret = rwnx_send_fhcustmsg_start_p2p_req(rwnx_hw, ssid, password, 0);
    if (ret)
    {
        LOG_E("p2p go start failed: %d\n", ret);
        return -RT_ERROR;
    }

    return RT_EOK;
}

static rt_err_t aic8800mc_wlan_dev_p2p_go_stop(struct rt_wlan_device *wlan)
{
    struct rwnx_hw *rwnx_hw;
    int ret;

    if (g_rwnx_plat == RT_NULL || g_rwnx_plat->sdiodev == RT_NULL)
    {
        LOG_E("aic8800mc not ready for p2p stop\n");
        return -RT_ERROR;
    }

    rwnx_hw = g_rwnx_plat->sdiodev->rwnx_hw;
    if (rwnx_hw == RT_NULL)
    {
        LOG_E("rwnx_hw is NULL\n");
        return -RT_ERROR;
    }

    ret = rwnx_send_fhcustmsg_stop_p2p_req(rwnx_hw);
    if (ret)
    {
        LOG_E("p2p go stop failed: %d\n", ret);
        return -RT_ERROR;
    }

    return RT_EOK;
}
#endif

static rt_err_t aic8800mc_wlan_dev_disconnect(struct rt_wlan_device *wlan)
{
    struct rwnx_hw *rwnx_hw;
    int ret;

    if (g_rwnx_plat == RT_NULL || g_rwnx_plat->sdiodev == RT_NULL)
    {
        LOG_E("aic8800mc not ready for disconnect\n");
        return -RT_ERROR;
    }

    rwnx_hw = g_rwnx_plat->sdiodev->rwnx_hw;
    if (rwnx_hw == RT_NULL)
    {
        LOG_E("rwnx_hw is NULL\n");
        return -RT_ERROR;
    }

    ret = rwnx_send_fhcustmsg_disconnect_req(rwnx_hw);
    if (ret)
    {
        LOG_E("disconnect req failed: %d\n", ret);
        return -RT_ERROR;
    }

    LOG_E("disconnected\n");
    return RT_EOK;
}

static rt_err_t aic8800mc_wlan_dev_ap_stop(struct rt_wlan_device *wlan)
{
    struct rwnx_hw *rwnx_hw;
    int ret;

    if (g_rwnx_plat == RT_NULL || g_rwnx_plat->sdiodev == RT_NULL)
    {
        LOG_E("aic8800mc not ready for ap stop\n");
        return -RT_ERROR;
    }

    rwnx_hw = g_rwnx_plat->sdiodev->rwnx_hw;
    if (rwnx_hw == RT_NULL)
    {
        LOG_E("rwnx_hw is NULL\n");
        return -RT_ERROR;
    }

    ret = rwnx_send_fhcustmsg_stop_ap_req(rwnx_hw);
    if (ret)
    {
        LOG_E("ap stop failed: %d\n", ret);
        return -RT_ERROR;
    }

    LOG_I("softap stopping\n");
    return RT_EOK;
}

static rt_err_t aic8800mc_wlan_dev_ap_deauth(struct rt_wlan_device *wlan, rt_uint8_t mac[])
{
    return -RT_ENOSYS;
}

static rt_err_t aic8800mc_wlan_dev_scan_stop(struct rt_wlan_device *wlan)
{
    return -RT_ENOSYS;
}

static int aic8800mc_wlan_dev_get_rssi(struct rt_wlan_device *wlan)
{
    struct rwnx_hw *rwnx_hw;
    struct fhcustmsg_wlan_status_cfm cfm;
    int ret;

    if (g_rwnx_plat == RT_NULL || g_rwnx_plat->sdiodev == RT_NULL)
        return -1;

    rwnx_hw = g_rwnx_plat->sdiodev->rwnx_hw;
    if (rwnx_hw == RT_NULL)
        return -1;

    ret = rwnx_send_fhcustmsg_wlan_status_req(rwnx_hw, &cfm);
    if (ret)
        return -1;

    return cfm.rssi;
}

static rt_err_t aic8800mc_wlan_dev_set_powersave(struct rt_wlan_device *wlan, int level)
{
    return -RT_ENOSYS;
}

static int aic8800mc_wlan_dev_get_powersave(struct rt_wlan_device *wlan)
{
    return 0;
}

static rt_err_t aic8800mc_wlan_dev_cfg_promisc(struct rt_wlan_device *wlan, rt_bool_t start)
{
    return -RT_ENOSYS;
}

static rt_err_t aic8800mc_wlan_dev_cfg_filter(struct rt_wlan_device *wlan, struct rt_wlan_filter *filter)
{
    return -RT_ENOSYS;
}

static rt_err_t aic8800mc_wlan_dev_set_channel(struct rt_wlan_device *wlan, int channel)
{
    return -RT_ENOSYS;
}

static int aic8800mc_wlan_dev_get_channel(struct rt_wlan_device *wlan)
{
    return -1;
}

static rt_err_t aic8800mc_wlan_dev_set_country(struct rt_wlan_device *wlan, rt_country_code_t country_code)
{
    return -RT_ENOSYS;
}

static rt_country_code_t aic8800mc_wlan_dev_get_country(struct rt_wlan_device *wlan)
{
    return RT_COUNTRY_CHINA;
}

static rt_err_t aic8800mc_wlan_dev_set_mac(struct rt_wlan_device *wlan, rt_uint8_t mac[])
{
    struct rwnx_hw *rwnx_hw;
    int ret;

    if (g_rwnx_plat == RT_NULL || g_rwnx_plat->sdiodev == RT_NULL)
        return -RT_ERROR;

    rwnx_hw = g_rwnx_plat->sdiodev->rwnx_hw;
    if (rwnx_hw == RT_NULL)
        return -RT_ERROR;

    ret = rwnx_send_fhcustmsg_set_mac_addr_req(rwnx_hw, mac);
    if (ret)
    {
        LOG_E("set mac failed: %d\n", ret);
        return -RT_ERROR;
    }

    rt_memcpy(g_custom_msg_vnet.mac_addr, mac, 6);
    return RT_EOK;
}

static rt_err_t aic8800mc_wlan_dev_get_mac(struct rt_wlan_device *wlan, rt_uint8_t mac[])
{
    if (g_custom_msg_vnet.mac_addr[0] || g_custom_msg_vnet.mac_addr[1] ||
            g_custom_msg_vnet.mac_addr[2] || g_custom_msg_vnet.mac_addr[3] ||
            g_custom_msg_vnet.mac_addr[4] || g_custom_msg_vnet.mac_addr[5])
    {
        rt_memcpy(mac, g_custom_msg_vnet.mac_addr, 6);
        return RT_EOK;
    }

    struct rwnx_hw *rwnx_hw;
    struct fhcustmsg_mac_addr_cfm cfm;
    int ret;

    if (g_rwnx_plat == RT_NULL || g_rwnx_plat->sdiodev == RT_NULL)
        return -RT_ERROR;

    rwnx_hw = g_rwnx_plat->sdiodev->rwnx_hw;
    if (rwnx_hw == RT_NULL)
        return -RT_ERROR;

    ret = rwnx_send_fhcustmsg_get_mac_addr_req(rwnx_hw, &cfm);
    if (ret)
    {
        LOG_E("get mac failed: %d\n", ret);
        return -RT_ERROR;
    }

    rt_memcpy(mac, cfm.mac_addr, 6);
    return RT_EOK;
}

int aic8800mc_wlan_set_sn(const rt_uint8_t *sn, rt_uint8_t sn_len)
{
    struct rwnx_hw *rwnx_hw;
    struct fhcustmsg_set_sn_cfm cfm;
    uint8_t sn_buf[SN_LEN] = {0};
    int ret;

    if (sn == RT_NULL || sn_len == 0 || sn_len > SN_LEN)
    {
        LOG_E("invalid sn param, len=%d\n", sn_len);
        return -RT_ERROR;
    }

    if (g_rwnx_plat == RT_NULL || g_rwnx_plat->sdiodev == RT_NULL)
    {
        LOG_E("aic8800mc not ready for set sn\n");
        return -RT_ERROR;
    }

    rwnx_hw = g_rwnx_plat->sdiodev->rwnx_hw;
    if (rwnx_hw == RT_NULL)
    {
        LOG_E("rwnx_hw is NULL\n");
        return -RT_ERROR;
    }

    /* pad with zeros so no 0xFF residue from the erased flash sector is written */
    rt_memcpy(sn_buf, sn, sn_len);

    ret = rwnx_send_fhcustmsg_set_sn_req(rwnx_hw, sn_buf, &cfm);
    if (ret || cfm.status != 0)
    {
        LOG_E("set sn req failed: %d, status=%d\n", ret, cfm.status);
        return -RT_ERROR;
    }

    return RT_EOK;
}

int aic8800mc_wlan_get_sn(rt_uint8_t *sn, rt_uint8_t *sn_len)
{
    struct rwnx_hw *rwnx_hw;
    struct fhcustmsg_get_sn_cfm cfm;
    uint8_t capacity;
    int ret;

    if (sn == RT_NULL || sn_len == RT_NULL || *sn_len == 0)
    {
        LOG_E("invalid sn param\n");
        return -RT_ERROR;
    }

    /* *sn_len is the capacity of sn on input, and the number of bytes filled on output */
    capacity = (*sn_len < SN_LEN) ? *sn_len : SN_LEN;

    if (g_rwnx_plat == RT_NULL || g_rwnx_plat->sdiodev == RT_NULL)
    {
        LOG_E("aic8800mc not ready for get sn\n");
        return -RT_ERROR;
    }

    rwnx_hw = g_rwnx_plat->sdiodev->rwnx_hw;
    if (rwnx_hw == RT_NULL)
    {
        LOG_E("rwnx_hw is NULL\n");
        return -RT_ERROR;
    }

    ret = rwnx_send_fhcustmsg_get_sn_req(rwnx_hw, &cfm);
    if (ret || cfm.status != 0)
    {
        LOG_E("get sn req failed: %d, status=%d\n", ret, cfm.status);
        return -RT_ERROR;
    }

    rt_memcpy(sn, cfm.sn, capacity);
    *sn_len = capacity;
    return RT_EOK;
}

static int aic8800mc_wlan_dev_recv(struct rt_wlan_device *wlan, void *buff, int len)
{
    return rt_wlan_dev_report_data(wlan, buff, len);
}

void aic8800mc_wlan_rx_data(void *buff, int len)
{
    struct rt_wlan_device *wlan = &aic8800mc_wlan_dev;

    /* The chip has a single radio mode; in AP mode all RX frames belong to the
     * AP device, otherwise they belong to the station device. */
    if ((aic8800mc_wlan_mode == RT_WLAN_AP) && (aic8800mc_wlan_ap_dev != RT_NULL))
    {
        wlan = aic8800mc_wlan_ap_dev;
    }

    aic8800mc_wlan_dev_recv(wlan, buff, len);
}

static int aic8800mc_wlan_dev_send(struct rt_wlan_device *wlan, void *buff, int len)
{
    if (p_netal_eth_env == RT_NULL || p_netal_eth_env->ops.eth_send == RT_NULL)
    {
        LOG_E("eth_send not ready\n");
        return -1;
    }

    p_netal_eth_env->ops.eth_send(buff, len);
    return len;
}

static const struct rt_wlan_dev_ops aic8800mc_wlan_ops =
{
    aic8800mc_wlan_dev_init,
    aic8800mc_wlan_dev_mode,
    aic8800mc_wlan_dev_scan,
    aic8800mc_wlan_dev_join,
    aic8800mc_wlan_dev_softap,
    aic8800mc_wlan_dev_disconnect,
    aic8800mc_wlan_dev_ap_stop,
    aic8800mc_wlan_dev_ap_deauth,
    aic8800mc_wlan_dev_scan_stop,
    aic8800mc_wlan_dev_get_rssi,
    aic8800mc_wlan_dev_set_powersave,
    aic8800mc_wlan_dev_get_powersave,
    aic8800mc_wlan_dev_cfg_promisc,
    aic8800mc_wlan_dev_cfg_filter,
    aic8800mc_wlan_dev_set_channel,
    aic8800mc_wlan_dev_get_channel,
    aic8800mc_wlan_dev_set_country,
    aic8800mc_wlan_dev_get_country,
    aic8800mc_wlan_dev_set_mac,
    aic8800mc_wlan_dev_get_mac,
    aic8800mc_wlan_dev_recv,
    aic8800mc_wlan_dev_send,
#ifdef AIC_ENABLE_P2P
    aic8800mc_wlan_dev_p2p_go_start,
    aic8800mc_wlan_dev_p2p_go_stop,
#else
    NULL,
    NULL,
#endif
};

void aic8800mc_wlan_report_event(rt_wlan_dev_event_t event, void *buff, int len)
{
    struct rt_wlan_buff wlan_buff;
    struct rt_wlan_device *wlan = &aic8800mc_wlan_dev;

    switch (event)
    {
    case RT_WLAN_DEV_EVT_AP_START:
    case RT_WLAN_DEV_EVT_AP_STOP:
    case RT_WLAN_DEV_EVT_AP_ASSOCIATED:
    case RT_WLAN_DEV_EVT_AP_DISASSOCIATED:
        if (aic8800mc_wlan_ap_dev != RT_NULL)
        {
            wlan = aic8800mc_wlan_ap_dev;
        }
        break;
    default:
        break;
    }

    wlan_buff.data = buff;
    wlan_buff.len = len;
    rt_wlan_dev_indicate_event_handle(wlan, event, &wlan_buff);
}

void aic8800mc_wlan_report_connect(void)
{
    aic8800mc_wlan_report_event(RT_WLAN_DEV_EVT_CONNECT, RT_NULL, 0);
}

void aic8800mc_wlan_report_disconnect(void)
{
    aic8800mc_wlan_report_event(RT_WLAN_DEV_EVT_DISCONNECT, RT_NULL, 0);
}

void aic8800mc_wlan_report_connect_fail(void)
{
    aic8800mc_wlan_report_event(RT_WLAN_DEV_EVT_CONNECT_FAIL, RT_NULL, 0);
}

void aic8800mc_wlan_report_scan_done(void)
{
    aic8800mc_wlan_report_event(RT_WLAN_DEV_EVT_SCAN_DONE, RT_NULL, 0);
}

void aic8800mc_wlan_report_scan_result(struct rt_wlan_info *info)
{
    struct rt_wlan_buff wlan_buff;
    wlan_buff.data = info;
    wlan_buff.len = sizeof(struct rt_wlan_info);
    rt_wlan_dev_indicate_event_handle(&aic8800mc_wlan_dev, RT_WLAN_DEV_EVT_SCAN_REPORT, &wlan_buff);
}

void aic8800mc_wlan_report_ap_start(void)
{
    aic8800mc_wlan_report_event(RT_WLAN_DEV_EVT_AP_START, RT_NULL, 0);
}

void aic8800mc_wlan_report_ap_stop(void)
{
    aic8800mc_wlan_report_event(RT_WLAN_DEV_EVT_AP_STOP, RT_NULL, 0);
}

void aic8800mc_wlan_report_ap_assoc(rt_uint8_t mac[])
{
    struct rt_wlan_info info;

    if (mac == RT_NULL)
        return;

    /* wlan_mgnt uses info.bssid as the STA MAC in AP mode */
    rt_memset(&info, 0, sizeof(info));
    rt_memcpy(info.bssid, mac, 6);
    aic8800mc_wlan_report_event(RT_WLAN_DEV_EVT_AP_ASSOCIATED, &info, sizeof(info));
}

void aic8800mc_wlan_report_ap_disassoc(rt_uint8_t mac[])
{
    struct rt_wlan_info info;

    if (mac == RT_NULL)
        return;

    rt_memset(&info, 0, sizeof(info));
    rt_memcpy(info.bssid, mac, 6);
    aic8800mc_wlan_report_event(RT_WLAN_DEV_EVT_AP_DISASSOCIATED, &info, sizeof(info));
}

int aic8800mc_wlan_init(void)
{
    rt_err_t ret;

    /*
     * Register both framework devices: wlan0 for the station role and wlan1
     * (RT_WLAN_DEVICE_AP_NAME) for the AP role. The chip keeps a single global
     * mode, but rt_wlan_start_ap()/AP events require a dedicated AP device.
     * wlan0 keeps flags 0 so the CLI can still switch it to AP mode at runtime.
     */
    rt_memset(&aic8800mc_wlan_dev, 0, sizeof(aic8800mc_wlan_dev));
    ret = rt_wlan_dev_register(&aic8800mc_wlan_dev,
                               RT_WLAN_DEVICE_STA_NAME,
                               &aic8800mc_wlan_ops,
                               0,
                               RT_NULL);
    if (ret != RT_EOK)
    {
        LOG_E("wlan dev register failed: %d\n", ret);
        return -1;
    }

    rt_memset(&aic8800mc_wlan_dev_ap, 0, sizeof(aic8800mc_wlan_dev_ap));
    ret = rt_wlan_dev_register(&aic8800mc_wlan_dev_ap,
                               RT_WLAN_DEVICE_AP_NAME,
                               &aic8800mc_wlan_ops,
                               RT_WLAN_FLAG_AP_ONLY,
                               RT_NULL);
    if (ret != RT_EOK)
    {
        LOG_E("wlan ap dev register failed: %d\n", ret);
        return -1;
    }

    /* Initialize the AP device right away: rt_wlan_dev_register() only registers
     * the device, while its mutex is created in the device init callback. Callers
     * such as the SoftAP example apply the AP MAC with rt_wlan_dev_set_mac()
     * before rt_wlan_set_mode(), which would take an uninitialized mutex.
     * rt_device_init() is idempotent (RT_DEVICE_FLAG_ACTIVATED), so the later
     * rt_wlan_dev_init() from rt_wlan_set_mode() only runs the mode control. */
    rt_device_init(&aic8800mc_wlan_dev_ap.device);

    LOG_E("aic8800mc wlan device registered: %s(STA) + %s(AP)\n",
          RT_WLAN_DEVICE_STA_NAME, RT_WLAN_DEVICE_AP_NAME);

    return 0;
}
INIT_PRE_APP_EXPORT(aic8800mc_wlan_init);


int aic8800mc_wifi_init(void)
{
    rt_err_t ret;

    aic8800mc_ap_mode_thread_init();

    ret = rt_wlan_set_mode(WLAN_DEV_NAME, RT_WLAN_STATION);
    if (ret != RT_EOK)
    {
        LOG_E("set_mode failed: %d\n", ret);
        return -1;
    }
    rt_kprintf("set_mode ret=%d\n", ret);
    return ret;
}
INIT_APP_EXPORT(aic8800mc_wifi_init);
