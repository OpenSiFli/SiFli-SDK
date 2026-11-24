/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "rtthread.h"
#include <string.h>
#include <sys/socket.h>

#include "bf0_hal.h"
#include <wlan_mgnt.h>
#include <wlan_dev.h>
#include <lwip/netif.h>
#include "mac_addr.h"

#define AP_SSID             "SiFli_AP"      /* SoftAP SSID */
/* SoftAP password (at least 8 chars), set to "" for an open network */
#define AP_PASSWORD         "12345678"
#define ECHO_SERVER_PORT    8888            /* TCP echo server port */
#define ECHO_BUF_SIZE       512             /* Echo buffer size */
/* The SoftAP path switches chip mode and reloads firmware first, so on a slow boot the
 * framework's AP_START event can arrive after rt_wlan_start_ap() 10 s wait expired: the
 * AP still comes up, only the call has already returned an error. Keep watching before
 * reporting a failure. */
#define AP_LATE_WAIT_MS     15000
#define AP_LATE_POLL_MS     200
/* AP role device: dual-device drivers (AIC8800D40/D40-N) register a dedicated AP device
 * (RT_WLAN_DEVICE_AP_NAME, default "wlan1", RT_WLAN_FLAG_AP_ONLY). Single-device drivers
 * (AIC8800MC, SWT6621) register only RT_WLAN_DEVICE_STA_NAME ("wlan0") and switch roles
 * with rt_wlan_set_mode(), so the AP has to be started on that same device. */
static const char *wifi_ap_dev_name(void)
{
    if (rt_device_find(RT_WLAN_DEVICE_AP_NAME) != RT_NULL)
        return RT_WLAN_DEVICE_AP_NAME;
    return RT_WLAN_DEVICE_STA_NAME;
}

/* The driver falls back to a hardcoded MAC when the module efuse is empty, so every board
 * would otherwise use the same address. Derive a per-board SoftAP address from the chip
 * UID instead (efuse offset 0, 128 bit): FNV-1a hash over the 16 UID bytes -> low 24 bit,
 * combined with a fixed locally-administered unicast prefix.
 * The MAC is only written into the driver RAM; never program the efuse. */
#define WIFI_UID_LEN            16
#define WIFI_MAC_UID_PREFIX_0   0x02        /* locally administered, unicast */
#define WIFI_MAC_UID_PREFIX_1   0x00
#define WIFI_MAC_UID_PREFIX_2   0x00

/**
 * @brief  Check whether the chip UID is programmed (not all-0 and not all-FF)
 */
static rt_bool_t wifi_uid_valid(const rt_uint8_t *uid, rt_size_t len)
{
    rt_uint8_t all_or = 0;
    rt_uint8_t all_and = 0xFF;
    rt_size_t i;

    for (i = 0; i < len; i++)
    {
        all_or |= uid[i];
        all_and &= uid[i];
    }

    return (all_or != 0) && (all_and != 0xFF);
}

/**
 * @brief  FNV-1a 32 bit hash over the whole UID, truncated to 24 bit
 */
static rt_uint32_t wifi_uid_hash24(const rt_uint8_t *uid, rt_size_t len)
{
    rt_uint32_t hash = 2166136261u;
    rt_size_t i;

    for (i = 0; i < len; i++)
    {
        hash ^= uid[i];
        hash *= 16777619u;
    }

    return hash & 0xFFFFFFu;
}

/**
 * @brief  Build the SoftAP MAC from the chip UID and write it into the driver RAM
 *
 * Must run after rt_wlan_set_mode(RT_WLAN_AP): that call creates the device lock used by
 * every rt_wlan_dev_* access, and it also creates the AP netif. Must run before
 * rt_wlan_start_ap(). The address is derived from the chip UID, so it is stable per board;
 * the 24-bit hash can collide across boards in theory, which is acceptable for an example.
 * Only RAM is updated; the module efuse is never programmed.
 * Drivers with a separate AP device (e.g. AIC wlan1) take the address directly;
 * single-device drivers derive the AP address from the base MAC, so the address is applied
 * through rt_wlan_set_mac(). Either way the AP netif hwaddr must be refreshed here,
 * otherwise DHCP/ARP frames still carry the default source address.
 */
static void wifi_mac_apply(void)
{
    rt_uint8_t uid[WIFI_UID_LEN];
    rt_uint8_t mac[MAC_ADDR_LEN];
    rt_uint32_t hash;
    rt_device_t ap_dev;
    struct netif *nif;

    rt_memset(uid, 0, sizeof(uid));
    if ((HAL_EFUSE_Read(0, uid, WIFI_UID_LEN) != WIFI_UID_LEN) ||
            !wifi_uid_valid(uid, sizeof(uid)))
    {
        rt_kprintf("[AP] Chip UID invalid (all 0 / all FF), keep driver MAC\n");
        return;
    }

    hash = wifi_uid_hash24(uid, sizeof(uid));
    mac[0] = WIFI_MAC_UID_PREFIX_0;
    mac[1] = WIFI_MAC_UID_PREFIX_1;
    mac[2] = WIFI_MAC_UID_PREFIX_2;
    mac[3] = (hash >> 16) & 0xFF;
    mac[4] = (hash >> 8) & 0xFF;
    mac[5] = hash & 0xFF;
    rt_kprintf("[AP] UID: %02x%02x%02x%02x..%02x%02x, hash24: %06x, MAC: " MACSTR "\n",
               uid[0], uid[1], uid[2], uid[3], uid[14], uid[15], hash, MAC2STR(mac));

    if (!mac_addr_is_valid(mac))
    {
        rt_kprintf("[AP] Derived MAC invalid, keep driver MAC\n");
        return;
    }

    ap_dev = rt_device_find(wifi_ap_dev_name());
    if (ap_dev != RT_NULL)
    {
        if (rt_wlan_dev_set_mac((struct rt_wlan_device *)ap_dev, mac) != RT_EOK)
        {
            /* The driver still transmits with its old address. Do not push the new
             * one into the netif, or the BSSID and the DHCP/ARP source MAC disagree. */
            rt_kprintf("[AP] AP MAC apply failed, driver keeps its own\n");
            return;
        }
    }
    else if (rt_wlan_set_mac(mac) != RT_EOK)
    {
        rt_kprintf("[AP] rt_wlan_set_mac failed, keep driver MAC\n");
        return;
    }

    /* rt_wlan_set_mode(AP) created the AP netif ("w1" for dual-device drivers, "w0" for
     * single-device ones) with the old MAC, so refresh it now. Do not fall back to w0 when
     * a dedicated AP device exists: that would put the AP address on the STA interface. */
    nif = netif_find((ap_dev != RT_NULL) ? "w1" : "w0");
    if (nif != RT_NULL)
        rt_memcpy(nif->hwaddr, mac, MAC_ADDR_LEN);
    else
        rt_kprintf("[AP] netif %s not found, hwaddr not synced\n",
                   (ap_dev != RT_NULL) ? "w1" : "w0");
}

static rt_thread_t ap_echo_tid = RT_NULL;

static void ap_echo_server_thread(void *param)
{
    int server_fd, client_fd;
    struct sockaddr_in server_addr, client_addr;
    socklen_t client_addr_len = sizeof(client_addr);
    char buf[ECHO_BUF_SIZE];
    int recv_len;
    int opt = 1;

    server_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (server_fd < 0)
    {
        rt_kprintf("[AP Echo] socket create failed\n");
        ap_echo_tid = RT_NULL;
        return;
    }

    if (setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt)) < 0)
    {
        rt_kprintf("[AP Echo] setsockopt failed\n");
        closesocket(server_fd);
        ap_echo_tid = RT_NULL;
        return;
    }

    memset(&server_addr, 0, sizeof(server_addr));
    server_addr.sin_family = AF_INET;
    server_addr.sin_addr.s_addr = INADDR_ANY;
    server_addr.sin_port = htons(ECHO_SERVER_PORT);

    if (bind(server_fd, (struct sockaddr *)&server_addr, sizeof(server_addr)) < 0)
    {
        rt_kprintf("[AP Echo] bind port %d failed\n", ECHO_SERVER_PORT);
        closesocket(server_fd);
        ap_echo_tid = RT_NULL;
        return;
    }

    if (listen(server_fd, 1) < 0)
    {
        rt_kprintf("[AP Echo] listen failed\n");
        closesocket(server_fd);
        ap_echo_tid = RT_NULL;
        return;
    }

    rt_kprintf("[AP Echo] server listening on port %d\n", ECHO_SERVER_PORT);

    while (1)
    {
        client_addr_len = sizeof(client_addr);
        client_fd = accept(server_fd, (struct sockaddr *)&client_addr, &client_addr_len);
        if (client_fd < 0)
        {
            rt_thread_mdelay(100);
            continue;
        }

        rt_kprintf("[AP Echo] client connected: %d.%d.%d.%d:%d\n",
                   client_addr.sin_addr.s_addr & 0xff,
                   (client_addr.sin_addr.s_addr >> 8) & 0xff,
                   (client_addr.sin_addr.s_addr >> 16) & 0xff,
                   (client_addr.sin_addr.s_addr >> 24) & 0xff,
                   ntohs(client_addr.sin_port));

        while (1)
        {
            recv_len = recv(client_fd, buf, sizeof(buf) - 1, 0);
            if (recv_len <= 0)
            {
                rt_kprintf("[AP Echo] client disconnected\n");
                break;
            }

            buf[recv_len] = '\0';
            rt_kprintf("[AP Echo] recv(%d): %s\n", recv_len, buf);

            if (send(client_fd, buf, recv_len, 0) < 0)
            {
                rt_kprintf("[AP Echo] send failed\n");
                break;
            }
        }

        closesocket(client_fd);
    }
}

static void ap_echo_server_start(void)
{
    if (ap_echo_tid != RT_NULL)
        return;

    ap_echo_tid = rt_thread_create("ap_echo", ap_echo_server_thread, RT_NULL,
                                   4096, 20, 10);
    if (ap_echo_tid != RT_NULL)
    {
        rt_thread_startup(ap_echo_tid);
    }
    else
    {
        rt_kprintf("[AP] create echo server thread failed\n");
    }
}

static void ap_auto_start_thread(void *param)
{
    const char *dev_name = wifi_ap_dev_name();
    rt_err_t ret;
    int waited;

    rt_kprintf("[AP] auto starting softap on %s: ssid=%s\n", dev_name, AP_SSID);

    ret = rt_wlan_set_mode(dev_name, RT_WLAN_AP);
    if (ret != RT_EOK)
    {
        rt_kprintf("[AP] set mode AP failed: %d\n", ret);
        return;
    }

    /* The device lock and the AP netif only exist after set_mode(AP). */
    wifi_mac_apply();

    ret = rt_wlan_start_ap(AP_SSID, AP_PASSWORD);
    if (ret != RT_EOK)
    {
        for (waited = 0; waited < AP_LATE_WAIT_MS; waited += AP_LATE_POLL_MS)
        {
            if (rt_wlan_ap_is_active())
                break;
            rt_thread_mdelay(AP_LATE_POLL_MS);
        }
        if (waited >= AP_LATE_WAIT_MS)
        {
            rt_kprintf("[AP] start ap failed: %d\n", ret);
            return;
        }
        rt_kprintf("[AP] start ap returned %d, but the AP is active now\n", ret);
    }

    ap_echo_server_start();

    rt_kprintf("[AP] softap is up, connect phone to \"%s\", TCP client -> <host ip>:%d\n",
               AP_SSID, ECHO_SERVER_PORT);
}

static int ap_stop(int argc, char **argv)
{
    rt_err_t ret;

    (void)argc;
    (void)argv;

    if (!rt_wlan_ap_is_active())
    {
        rt_kprintf("[AP] softap is not active\n");
        return 0;
    }

    ret = rt_wlan_ap_stop();
    if (ret != RT_EOK)
    {
        rt_kprintf("[AP] stop ap failed: %d\n", ret);
        return -1;
    }

    rt_kprintf("[AP] softap stopped\n");
    return 0;
}
MSH_CMD_EXPORT(ap_stop, stop softap);

int main(void)
{
    rt_thread_t tid;

    rt_kprintf("SoftAP example\n");
    rt_kprintf(" auto start softap : %s, echo server port %d\n", AP_SSID, ECHO_SERVER_PORT);

    rt_kprintf("[AP] wifi driver ready\n");

    tid = rt_thread_create("ap_auto", ap_auto_start_thread, RT_NULL, 6144, 20, 10);
    if (tid != RT_NULL)
    {
        rt_thread_startup(tid);
    }
    else
    {
        rt_kprintf("[AP] create auto start thread failed\n");
    }

    while (1)
    {
        rt_thread_mdelay(10000);
    }

    return 0;
}
