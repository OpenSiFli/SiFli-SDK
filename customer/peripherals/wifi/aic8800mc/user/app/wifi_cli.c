/**
 * @attention
 * Copyright (c) 2018-2024 AICSemi Ltd. All rights reserved.
 * Copyright (c) 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <rtthread.h>
#include "wifi_cli.h"
#include "wifi_if.h"
#include "osal_debug.h"
#include "osal_service.h"
#include <stdio.h>
#include <string.h>
#include "rwnx_msg_tx.h"
#include "fhostif_cmd.h"
#include "aic8800mc_wlan_port.h"
#include "aic_ota.h"
#include "lwip/netif.h"
#include "netdev.h"
#include "netal_service.h"
#ifdef RT_USING_WIFI
    #include <wlan_mgnt.h>
#endif

#ifdef AIC_ENABLE_P2P

    #include <netdb.h>
    #include <sys/socket.h>
    #define P2P_ECHO_SERVER_PORT    8888
    #define P2P_ECHO_BUF_SIZE       512

#endif

static rt_thread_t g_p2p_echo_tid = RT_NULL;


typedef struct _cmd_entry
{
    char *command;
    void (*function)(int, char **);
} cmd_entry;

extern struct aic_sdio_dev *g_sdio_dev;
#define CLI_RWNX_HW     g_sdio_dev->rwnx_hw

static void cmd_help(int argc, char **argv);

#define WIFI_NOT_ON_EXIT()  \
do { \
    if (g_sdio_dev == NULL) {   \
        DBG_APP_ERR("wifi is off\n");   \
        return; \
    }   \
} while(0)

static void cmd_exit(int argc, char **argv)
{
    DBG_APP_INF("delete wifi cli task\n");
    rtos_task_delete(NULL);
}

static void cmd_wifi_on(int argc, char **argv)
{
    wifi_open();

    DBG_APP_INF("Enter wifi on\n");
}

static void cmd_wifi_off(int argc, char **argv)
{
    //WIFI_NOT_ON_EXIT();

    wifi_close();

    DBG_APP_INF("Exit wifi off\n");
}

static void cmd_wlan_status_get(int argc, char **argv)
{
    int ret;
    struct fhcustmsg_wlan_status_cfm cfm;

    WIFI_NOT_ON_EXIT();

    ret = rwnx_send_fhcustmsg_wlan_status_req(CLI_RWNX_HW, &cfm);
    if (ret)
    {
        DBG_APP_ERR("fhcustmsg_wlan_status_get fail: %d\n", ret);
        return;
    }
    if (cfm.status == WLAN_DISCONNECT)
    {
        DBG_APP_INF("wlan_status: disconnect\n");
    }
    else if (cfm.status == WLAN_CONNECTED)
    {
        DBG_APP_INF("wlan_status: connected\n");
        DBG_APP_INF("ssid: \'%s\' (%3d dBm) akm=%d\n", cfm.ussid, cfm.rssi, cfm.akm);
        DBG_MACIF_INF("bssid: %02x:%02x:%02x:%02x:%02x:%02x\n", cfm.bssid[0], cfm.bssid[1],
                      cfm.bssid[2], cfm.bssid[3], cfm.bssid[4], cfm.bssid[5]);
        DBG_APP_INF("ip: %d.%d.%d.%d,  gw: %d.%d.%d.%d,  mk: %d.%d.%d.%d\n",
                    (cfm.ip >> 0) & 0xff, (cfm.ip >> 8) & 0xff, (cfm.ip >> 16) & 0xff, (cfm.ip >> 24) & 0xff,
                    (cfm.gw >> 0) & 0xff, (cfm.gw >> 8) & 0xff, (cfm.gw >> 16) & 0xff, (cfm.gw >> 24) & 0xff,
                    (cfm.mk >> 0) & 0xff, (cfm.mk >> 8) & 0xff, (cfm.mk >> 16) & 0xff, (cfm.mk >> 24) & 0xff);
        DBG_APP_INF("dns1: %d.%d.%d.%d,  dns2: %d.%d.%d.%d\n",
                    (cfm.dns1 >> 0) & 0xff, (cfm.dns1 >> 8) & 0xff, (cfm.dns1 >> 16) & 0xff, (cfm.dns1 >> 24) & 0xff,
                    (cfm.dns2 >> 0) & 0xff, (cfm.dns2 >> 8) & 0xff, (cfm.dns2 >> 16) & 0xff, (cfm.dns2 >> 24) & 0xff);
        DBG_APP_INF("freq: %d, width %d, format %d, rate %d\n", cfm.freq, cfm.width, cfm.format, cfm.max_rate);

#if 0
//#ifdef RT_USING_NETDEV
#ifdef RT_USING_WIFI
        const char *netdev_name = "w0";
#else
        const char *netdev_name = "e0";
#endif
        struct netdev *netdev = netdev_get_by_name(netdev_name);
        if (netdev && !(netdev->flags & NETDEV_FLAG_LINK_UP))
        {
#if defined(CONFIG_VNET_MODE)
            ret = netal_eth_protocol_linkchange(1);
            if (ret)
            {
                DBG_MACIF_ERR("eth linkchange err: %d\n", ret);
                return;
            }
            ret = netal_eth_protocol_addrinfoset(&cfm.ip, &cfm.mk, &cfm.gw);
            if (ret)
            {
                DBG_MACIF_ERR("eth addrinfoset err: %d\n", ret);
                return;
            }
#endif

            netdev_set_dns_server(netdev, 0, (ip_addr_t *)&cfm.dns1);
            netdev_set_dns_server(netdev, 1, (ip_addr_t *)&cfm.dns2);
        }
#endif
    }
    else if (cfm.status == WLAN_SCANNING)
    {
        DBG_APP_INF("wlan_status: scanning\n");
    }
    else if (cfm.status == WLAN_CONNECTING)
    {
        DBG_APP_INF("wlan_status: connecting\n");
        DBG_APP_INF("ssid: \'%s\' (%3d dBm) akm=%d\n", cfm.ussid, cfm.rssi, cfm.akm);

    }
    else
    {
        DBG_APP_ERR("wlan_status: invalid status\n");
    }
}

static void cmd_sta_connect(int argc, char **argv)
{
    int ret;
    char *ssid, *passwd = NULL;

    WIFI_NOT_ON_EXIT();

    if ((argc < 2) || (argc > 3))
    {
        DBG_APP_ERR("Usage: connect SSID <PASSWORD>\n");
        return;
    }
    ssid = argv[1];
    if (argc > 2)
    {
        passwd = argv[2];
    }
    DBG_APP_INF("connect ssid=%s\n", ssid);
    ret = rwnx_send_fhcustmsg_connect_req(CLI_RWNX_HW, ssid, passwd);
    if (ret)
    {
        DBG_APP_ERR("fhcustmsg_connect_req fail: %d\n", ret);
        return;
    }
    DBG_APP_INF("connecting...\n");
}

static void cmd_wifi_scan(int argc, char **argv)
{
    int ret;

    WIFI_NOT_ON_EXIT();

    ret = rwnx_send_fhcustmsg_scan_req(CLI_RWNX_HW);
    if (ret)
    {
        DBG_APP_ERR("fhcustmsg_scan_req fail: %d\n", ret);
#ifdef WK_WIFI_SUPPORT
        hl_if_data_t *rt_msg = service_fill_msg(WIFI_APP, WIFI_AP_LIST_IND, NULL, 0);
        rt_err_t err = send_msg_to_preprocess_thread(rt_msg, sizeof(rt_msg));
#endif
        return;
    }
    DBG_APP_INF("scanning...\n");
}

static void cmd_sta_disconnect(int argc, char **argv)
{
    int ret;

    WIFI_NOT_ON_EXIT();

    ret = rwnx_send_fhcustmsg_disconnect_req(CLI_RWNX_HW);
    if (ret)
    {
        DBG_APP_ERR("fhcustmsg_disconnect_req fail: %d\n", ret);
        return;
    }
    DBG_APP_INF("disconnecting...\n");
}

static void cmd_enter_sleep(int argc, char **argv)
{
    int ret;
    uint8_t lvl = PM_LEVEL_LIGHT_SLEEP;
    struct fhcustmsg_sleep_cfm cfm;

    WIFI_NOT_ON_EXIT();

    ret = rwnx_send_fhcustmsg_enter_sleep_req(CLI_RWNX_HW, lvl, &cfm);
    if (ret)
    {
        DBG_APP_ERR("fhcustmsg_enter_sleep_req fail: %d\n", ret);
        return;
    }
    if (cfm.status == 0)
    {
        DBG_APP_INF("Enter sleep success\n");
    }
    else
    {
        DBG_APP_INF("Enter sleep fail: %d\n", cfm.status);
    }
}

static void cmd_exit_sleep(int argc, char **argv)
{
    int ret;

    WIFI_NOT_ON_EXIT();

    ret = rwnx_send_fhcustmsg_exit_sleep_req(CLI_RWNX_HW);
    if (ret)
    {
        DBG_APP_ERR("fhcustmsg_exit_sleep_req fail: %d\n", ret);
        return;
    }
    DBG_APP_INF("Exit sleep\n");
}

static void cmd_suspend(int argc, char **argv)
{
    int ret;
    uint8_t lvl = PM_LEVEL_DEEP_SLEEP;
    struct fhcustmsg_sleep_cfm cfm;

    WIFI_NOT_ON_EXIT();

    ret = rwnx_send_fhcustmsg_enter_sleep_req(CLI_RWNX_HW, lvl, &cfm);
    if (ret)
    {
        DBG_APP_ERR("fhcustmsg_enter_sleep_req fail: %d\n", ret);
        return;
    }

    if (cfm.status == 0)
    {
        wifi_if_sdio_suspend();
        DBG_APP_INF("Enter suspend success\n");
    }
    else
    {
        DBG_APP_INF("Enter suspend fail: %d\n", cfm.status);
    }
}

static void cmd_resume(int argc, char **argv)
{
    int ret;

    wifi_if_sdio_resume();

    DBG_APP_INF("Enter resume\n");
}

/* Pulse the wake pin only, without rebuilding sdio. Used to wake the module out
   of LIGHT sleep (sdio link is kept). For DEEP sleep use wifi_resume instead. */
static void cmd_wifi_wakeup(int argc, char **argv)
{
    wifi_if_wakeup();

    DBG_APP_INF("Pulse wakeup pin\n");
}

#define MAC_FMT "%02x:%02x:%02x:%02x:%02x:%02x"

static void cmd_sta_get_mac(int argc, char **argv)
{
    int ret;
    struct fhcustmsg_mac_addr_cfm cfm;

    WIFI_NOT_ON_EXIT();

    ret = rwnx_send_fhcustmsg_get_mac_addr_req(CLI_RWNX_HW, &cfm);
    if (ret)
    {
        DBG_APP_ERR("fhcustmsg_get_mac_addr_req fail: %d\n", ret);
        return;
    }
    DBG_APP_INF("mac: "MAC_FMT"\n",
                cfm.mac_addr[0], cfm.mac_addr[1], cfm.mac_addr[2], cfm.mac_addr[3], cfm.mac_addr[4], cfm.mac_addr[5]);
}

static void cmd_sta_set_mac(int argc, char **argv)
{
    int ret;
    uint32_t mac_int[6];
    uint8_t mac_addr[6];

    WIFI_NOT_ON_EXIT();

    if (argc != 2)
    {
        DBG_APP_ERR("Usage: setmac xx:xx:xx:xx:xx:xx\n");
        return;
    }

    ret = sscanf(argv[1], MAC_FMT, &mac_int[0], &mac_int[1], &mac_int[2], \
                 &mac_int[3], &mac_int[4], &mac_int[5]);
    if (6 != ret)
    {
        DBG_APP_ERR("mac argument error\n");
        return;
    }
    for (int i = 0; i < 6; i++)
        mac_addr[i] = mac_int[i];

    ret = rwnx_send_fhcustmsg_set_mac_addr_req(CLI_RWNX_HW, mac_addr);
    if (ret)
    {
        DBG_APP_ERR("fhcustmsg_set_mac_addr_req fail: %d\n", ret);
        return;
    }
    DBG_APP_INF("set mac "MAC_FMT" success\n", mac_addr[0], mac_addr[1], mac_addr[2], mac_addr[3], mac_addr[4], mac_addr[5]);
}


#include "ota_test_bin.h"

static int parse_fw_version(const char *version, int *major, int *minor, int *patch)
{
    const char *p = version;
    int v_major = 0;
    int v_minor = 0;
    int v_patch = 0;

    if (p == NULL || *p == '\0')
    {
        return -1;
    }

    if (*p == 'v' || *p == 'V')
    {
        p++;
    }

    if (sscanf(p, "%d.%d.%d", &v_major, &v_minor, &v_patch) != 3)
    {
        return -1;
    }

    if (major) *major = v_major;
    if (minor) *minor = v_minor;
    if (patch) *patch = v_patch;
    return 0;
}

static int is_fw_version_newer(const char *new_version, const char *old_version)
{
    int new_major = 0;
    int new_minor = 0;
    int new_patch = 0;
    int old_major = 0;
    int old_minor = 0;
    int old_patch = 0;

    if (parse_fw_version(new_version, &new_major, &new_minor, &new_patch) != 0)
    {
        DBG_APP_ERR("invalid new fw version: %s\n", new_version);
        return 0;
    }

    if (parse_fw_version(old_version, &old_major, &old_minor, &old_patch) != 0)
    {
        DBG_APP_ERR("invalid old fw version: %s\n", old_version);
        return 0;
    }

    if (new_major > old_major)
    {
        return 1;
    }
    if (new_major < old_major)
    {
        return 0;
    }
    if (new_minor > old_minor)
    {
        return 1;
    }
    if (new_minor < old_minor)
    {
        return 0;
    }
    return new_patch > old_patch;
}

/* ota_test <image> <mode>
 *   image 1: use host_wb_bin (host_wb_bin_FW_VERSION, host_wb_bin_size)
 *   image 2: use host_wb_bin1 (host_wb_bin_FW_VERSION1, host_wb_bin_size1)
 *   mode 0 : uncompressed raw image
 *   mode 1 : LZMA package
 */
static void cmd_wifi_ota(int argc, char **argv)
{
    int ret;
    int mode;
    const unsigned char *image;
    const char *fw_version;
    long int image_size;
    struct fhcustmsg_get_fw_version_cfm cfm;
    int need_ota = 0;

    WIFI_NOT_ON_EXIT();

    if (argc != 2)
    {
        DBG_APP_ERR("Usage: ota_test <mode=0|1>\n");
        return;
    }

    if (sscanf(argv[1], "%d", &mode) != 1 || (mode != AIC_OTA_MODE_NORMAL && mode != AIC_OTA_MODE_LZMA))
    {
        DBG_APP_ERR("ota_test mode error: %s\n", argv[2]);
        return;
    }


    image = host_wb_bin;
    fw_version = host_wb_bin_FW_VERSION;
    image_size = host_wb_bin_size;


    if (is_fw_version_newer(fw_version, "v0.2.0"))
    {
        ret = rwnx_send_fhcustmsg_get_fw_version_req(CLI_RWNX_HW, &cfm);
        if (ret)
        {
            DBG_APP_INF("skip wifi fw version query for target %s because current wifi fw version API unsupported or failed: %d\n",
                        fw_version, ret);
        }
        else
        {
            DBG_APP_INF("wifi fw version: %s, target fw version: %s\n", cfm.version, fw_version);
            if (is_fw_version_newer(fw_version, cfm.version))
            {
                need_ota = 1;
            }
            else
            {
                DBG_APP_INF("target fw version %s is not newer than current wifi fw version %s, skip ota\n",
                            fw_version, cfm.version);
                return;
            }
        }
    }
    else
    {
        DBG_APP_INF("target fw version %s is not newer than v0.2.0, skip wifi fw version query and continue ota\n",
                    fw_version);
        need_ota = 1;
    }

    DBG_APP_INF("ota_test: mode %s, version %s, size %ld\n",
                (AIC_OTA_MODE_LZMA == mode) ? "lzma" : "normal",
                fw_version,
                image_size);

    if (!need_ota)
    {
        return;
    }

    ret = aic_host_ota(CLI_RWNX_HW, (uint8_t *)image, image_size,
                       fw_version, mode);
    if (ret == -1)
    {
        DBG_APP_ERR("host ota fail: %d\n", ret);
        return;
    }
    if (ret == 0)
        DBG_APP_INF("ota success, rebooting...\n");
    else if ((ret >= -7) && (ret < -1))
        DBG_APP_INF("ota error, rebooting...\n");

    {
        uint32_t delay_sec = (uint32_t)(image_size / 60000UL);
        if (delay_sec == 0)
        {
            delay_sec = 1;
        }
        DBG_APP_INF("ota wait delay: %u s (bin_size=%ld)\n", delay_sec, image_size);
        /* The module is about to reboot and the old SDIO card will disappear; switch to timer-based polling for re-detection. */
        wifi_if_sdio_detect_poll_start(delay_sec);
    }

    // rt_thread_mdelay(10000);
    // extern void rt_hw_cpu_reset(void);
    // rt_hw_cpu_reset();

}

static void cmd_wifi_get_fw_version(int argc, char **argv)
{
    int ret;
    struct fhcustmsg_get_fw_version_cfm cfm;
    const char *label[4] = { "ota version", "sdk version", "sdk build  ", "usr build  " };
    char *p;
    int i = 0;

    WIFI_NOT_ON_EXIT();

    ret = rwnx_send_fhcustmsg_get_fw_version_req(CLI_RWNX_HW, &cfm);
    if (ret)
    {
        DBG_APP_ERR("fhcustmsg_get_fw_version_req fail: %d\n", ret);
        return;
    }

    cfm.version[sizeof(cfm.version) - 1] = '\0';

    for (p = cfm.version; (*p != '\0') && (i < 4); i++)
    {
        char *field = p;

        while ((*p != '\0') && (*p != '|'))
        {
            p++;
        }

        if (*p == '|')
        {
            *p = '\0';
            p++;
        }

        DBG_APP_INF("%s: %s\n", label[i], field);
    }
}

static char peek_char(uint8_t c)
{
    return (c >= 0x20 && c <= 0x7e) ? (char)c : '.';
}

/* Temporary debug command: read the module address space (flash is mapped at 0x08000000) to check flash layout/version */
static void cmd_wifi_peek(int argc, char **argv)
{
    uint32_t addr;
    int cnt = 1;
    int i;

    WIFI_NOT_ON_EXIT();

    if (argc < 2 || argc > 3 || sscanf(argv[1], "%x", &addr) != 1)
    {
        DBG_APP_ERR("Usage: peek <addr(hex)> [word_cnt]\n");
        return;
    }
    if (argc == 3 && sscanf(argv[2], "%d", &cnt) != 1)
    {
        DBG_APP_ERR("invalid word_cnt: %s\n", argv[2]);
        return;
    }
    if (cnt < 1)
        cnt = 1;
    else if (cnt > 64)
        cnt = 64;

    for (i = 0; i < cnt; i++)
    {
        struct dbg_mem_read_cfm cfm;
        uint8_t *p = (uint8_t *)&cfm.memdata;
        uint32_t cur = addr + i * 4;
        int ret;

        ret = rwnx_send_dbg_mem_read_req(CLI_RWNX_HW, cur, &cfm);
        if (ret)
        {
            DBG_APP_ERR("peek 0x%08x fail: %d\n", cur, ret);
            return;
        }

        DBG_APP_INF("0x%08x: %08x  %c%c%c%c\n", cur, cfm.memdata,
                    peek_char(p[0]), peek_char(p[1]), peek_char(p[2]), peek_char(p[3]));
    }
}

static void cmd_wifi_reset(int argc, char **argv)
{
    int ret;

    WIFI_NOT_ON_EXIT();

    ret = rwnx_send_fhcustmsg_reset_req(CLI_RWNX_HW);
    if (ret)
    {
        DBG_APP_ERR("fhcustmsg_reset_req fail: %d\n", ret);
        return;
    }
    DBG_APP_INF("reseting...\n");
}

static void cmd_wifi_sta_cfg(int argc, char **argv)
{
    struct fhcustmsg_sta_cfg_cfm cfm;
    int op = STA_CFG_REQ_OP_GET_LIST;
    int enable = 0;
    char *ssid = NULL;
    int ret;

    WIFI_NOT_ON_EXIT();

    if (argc == 2 && !strcmp(argv[1], "clear"))
    {
        op = STA_CFG_REQ_OP_CLEAR;
    }

    if (argc == 3 && !strcmp(argv[1], "enable"))
    {
        op = STA_CFG_REQ_OP_SET;
        enable = 1;
        ssid = argv[2];
    }

    if (argc == 3 && !strcmp(argv[1], "disable"))
    {
        op = STA_CFG_REQ_OP_SET;
        enable = 0;
        ssid = argv[2];
    }

    if (argc == 3 && !strcmp(argv[1], "delete"))
    {
        op = STA_CFG_REQ_OP_DELETE;
        enable = 0;
        ssid = argv[2];
    }

    ret = rwnx_send_fhcustmsg_sta_cfg_req(CLI_RWNX_HW, op, ssid, enable, &cfm);
    if (ret)
    {
        DBG_APP_ERR("fhcustmsg_sta_cfg_req fail: %d\n", ret);
        return;
    }

    DBG_APP_INF("fhcustmsg_sta_cfg_req result %d\n", cfm.status);

    if (cfm.status == 0)
    {
        if (op == STA_CFG_REQ_OP_GET_LIST)
        {
            for (int i = 0; i < cfm.count; i++)
                DBG_APP_INF("[%d] %s AKM=%d SSID=%s PWD=%s\n", i, cfm.sta_info[i].enable ? "enable" : "disable",
                            cfm.sta_info[i].akm, cfm.sta_info[i].ssid, cfm.sta_info[i].pw);
        }
    }
}

static void cmd_wifi_set_sn(int argc, char **argv)
{
    int len, ret;

    WIFI_NOT_ON_EXIT();

    if (argc != 2)
    {
        DBG_APP_ERR("Usage: setsn <SN>\n");
        return;
    }

    len = strlen(argv[1]);
    if (len <= 0 || len > SN_LEN)
    {
        DBG_APP_ERR("SN length %d out of range (1~%d)\n", len, SN_LEN);
        return;
    }

    ret = aic8800mc_wlan_set_sn((const rt_uint8_t *)argv[1], (rt_uint8_t)len);
    DBG_APP_INF("set sn result %d\n", ret);
}

static void cmd_wifi_get_sn(int argc, char **argv)
{
    rt_uint8_t sn[SN_LEN + 1] = {0};
    rt_uint8_t sn_len = sizeof(sn);     /* in: buffer capacity, out: SN length read */
    int ret;

    WIFI_NOT_ON_EXIT();

    ret = aic8800mc_wlan_get_sn(sn, &sn_len);
    if (ret != 0)
    {
        DBG_APP_ERR("get sn fail: %d\n", ret);
        return;
    }

    DBG_APP_INF("get sn result %d, sn=%.*s\n", ret, sn_len, sn);
}

// P2P (WiFi Direct) command handlers

#ifdef AIC_ENABLE_P2P

static void cmd_wifi_p2p_start(int argc, char **argv)
{
    int ret;
    char *ssid, *passwd = NULL;

    WIFI_NOT_ON_EXIT();

    if (argc < 2)
    {
        DBG_APP_ERR("Usage: wifi_p2p_start SSID <PASSWORD>\n");
        return;
    }
    ssid = argv[1];
    if (argc > 2)
        passwd = argv[2];

    DBG_APP_INF("starting P2P GO: ssid=%s\n", ssid);
    ret = rwnx_send_fhcustmsg_start_p2p_req(CLI_RWNX_HW, ssid, passwd, 0);
    if (ret)
    {
        DBG_APP_ERR("start P2P GO fail: %d\n", ret);
        return;
    }
    DBG_APP_INF("P2P GO starting...\n");
}

static void cmd_wifi_p2p_stop(int argc, char **argv)
{
    int ret;

    WIFI_NOT_ON_EXIT();

    DBG_APP_INF("stopping P2P GO\n");
    ret = rwnx_send_fhcustmsg_stop_p2p_req(CLI_RWNX_HW);
    if (ret)
    {
        DBG_APP_ERR("stop P2P GO fail: %d\n", ret);
        return;
    }
    DBG_APP_INF("P2P GO stopped\n");
}

static void cmd_wifi_p2p_auto_go_start(int argc, char **argv)
{
    int ret;
    const char *ssid = "DIRECT-SiFli";
    const char *passwd = "12345678";

    WIFI_NOT_ON_EXIT();

    if (argc >= 2)
        ssid = argv[1];
    if (argc >= 3)
        passwd = argv[2];

    DBG_APP_INF("auto starting P2P GO: ssid=%s\n", ssid);
    ret = rwnx_send_fhcustmsg_start_p2p_req(CLI_RWNX_HW, ssid, passwd, 0);
    if (ret)
    {
        DBG_APP_ERR("auto start P2P GO fail: %d\n", ret);
        return;
    }
    DBG_APP_INF("P2P GO auto starting...\n");
}

static void p2p_echo_server_thread(void *param)
{
    int server_fd, client_fd;
    struct sockaddr_in server_addr, client_addr;
    socklen_t client_addr_len = sizeof(client_addr);
    char buf[P2P_ECHO_BUF_SIZE];
    int recv_len;

    server_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (server_fd < 0)
    {
        DBG_APP_ERR("p2p_echo: socket create failed\n");
        goto exit;
    }

    /* allow immediate rebind after close */
    int opt = 1;
    setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    memset(&server_addr, 0, sizeof(server_addr));
    server_addr.sin_family = AF_INET;
    server_addr.sin_addr.s_addr = INADDR_ANY;
    server_addr.sin_port = htons(P2P_ECHO_SERVER_PORT);

    if (bind(server_fd, (struct sockaddr *)&server_addr, sizeof(server_addr)) < 0)
    {
        DBG_APP_ERR("p2p_echo: bind port %d failed\n", P2P_ECHO_SERVER_PORT);
        closesocket(server_fd);
        goto exit;
    }

    if (listen(server_fd, 1) < 0)
    {
        DBG_APP_ERR("p2p_echo: listen failed\n");
        closesocket(server_fd);
        goto exit;
    }

    DBG_APP_INF("P2P echo server listening on port %d, connect from phone app\n", P2P_ECHO_SERVER_PORT);

    while (1)
    {
        client_fd = accept(server_fd, (struct sockaddr *)&client_addr, &client_addr_len);
        if (client_fd < 0)
        {
            DBG_APP_ERR("p2p_echo: accept failed\n");
            continue;
        }

        DBG_APP_INF("P2P echo: client connected\n");

        while (1)
        {
            recv_len = recv(client_fd, buf, sizeof(buf) - 1, 0);
            if (recv_len <= 0)
            {
                DBG_APP_INF("P2P echo: client disconnected\n");
                break;
            }
            buf[recv_len] = '\0';
            DBG_APP_INF("P2P echo recv(%d): %s\n", recv_len, buf);

            /* echo back */
            send(client_fd, buf, recv_len, 0);
        }
        closesocket(client_fd);
    }

exit:
    g_p2p_echo_tid = RT_NULL;
}

static void cmd_p2p_echo_test(int argc, char **argv)
{
    (void)argc;
    (void)argv;

    if (g_p2p_echo_tid)
    {
        DBG_APP_INF("P2P echo server already running\n");
        return;
    }

    g_p2p_echo_tid = rt_thread_create("p2p_echo", p2p_echo_server_thread, NULL, 4096, RT_THREAD_PRIORITY_MAX - 3, 20);
    if (g_p2p_echo_tid)
        rt_thread_startup(g_p2p_echo_tid);
}

#endif /* AIC_ENABLE_P2P */

// SoftAP command handlers

#ifdef RT_USING_WIFI

#define CLI_WLAN_DEV_NAME   "wlan0"

static void cmd_wifi_ap_start(int argc, char **argv)
{
    rt_err_t ret;
    const char *ssid;
    const char *passwd = RT_NULL;

    WIFI_NOT_ON_EXIT();

    if (argc < 2)
    {
        DBG_APP_ERR("Usage: wifi_ap_start SSID <PASSWORD>\n");
        return;
    }
    ssid = argv[1];
    if (argc > 2)
        passwd = argv[2];

    DBG_APP_INF("starting AP: ssid=%s\n", ssid);

    /* Switch wlan0 to AP role and start the softap.
     * rt_wlan_start_ap() returns after the AP_START event is reported
     * by the driver (firmware's START_AP_IND), or on timeout. */
    ret = rt_wlan_set_mode(CLI_WLAN_DEV_NAME, RT_WLAN_AP);
    if (ret != RT_EOK)
    {
        DBG_APP_ERR("set AP mode fail: %d\n", ret);
        return;
    }

    ret = rt_wlan_start_ap(ssid, passwd);
    if (ret != RT_EOK)
    {
        DBG_APP_ERR("start AP fail: %d\n", ret);
        return;
    }

    DBG_APP_INF("AP started, ssid=%s\n", ssid);
}

static void cmd_wifi_ap_stop(int argc, char **argv)
{
    rt_err_t ret;

    WIFI_NOT_ON_EXIT();

    DBG_APP_INF("stopping AP\n");
    ret = rt_wlan_ap_stop();
    if (ret != RT_EOK)
    {
        DBG_APP_ERR("stop AP fail: %d\n", ret);
        return;
    }

    DBG_APP_INF("AP stopped\n");
}

#endif /* RT_USING_WIFI */

#if 0
static void cmd_http_request(int argc, char **argv)
{
    static char uri_get_wallpaper[256];
    int ret;

    WIFI_NOT_ON_EXIT();

    if (argc != 2)
    {
        DBG_APP_ERR("Usage: http_request pagenum\n");
        return;
    }
    rt_snprintf(uri_get_wallpaper, sizeof(uri_get_wallpaper),
                "http://test.iwhopro.com"
                "/howeartest/wifi/wallpaper/wallpaperMarket/selectWifiWallpaperPageByType?"
                "bluetoothName=%s&projectCode=3859"
                "&pageNum=%s&pageSize=1&styleId=5", "HK9%20Ultra%20Max", argv[1]);

    ret = rwnx_send_fhcustmsg_http_req(CLI_RWNX_HW, uri_get_wallpaper);
    if (ret)
    {
        DBG_APP_ERR("fhcustmsg_http_request_req fail: %d\n", ret);
        return;
    }
    DBG_APP_INF("http request...\n");
}
#endif

static const cmd_entry wifi_cli_cmd_list[] =
{
    {"wifi_on", cmd_wifi_on},
    {"wifi_off", cmd_wifi_off},
    {"status",  cmd_wlan_status_get},
    {"connect", cmd_sta_connect},
    {"scan", cmd_wifi_scan},
    {"disconnect", cmd_sta_disconnect},
    {"enter_sleep", cmd_enter_sleep},
    {"exit_sleep", cmd_exit_sleep},
    {"getmac", cmd_sta_get_mac},
    {"setmac", cmd_sta_set_mac},
    {"ota_test", cmd_wifi_ota},
    {"ver", cmd_wifi_get_fw_version},
    {"peek", cmd_wifi_peek},
    {"reset", cmd_wifi_reset},
    {"sta_cfg", cmd_wifi_sta_cfg},
    {"setsn", cmd_wifi_set_sn},
    {"getsn", cmd_wifi_get_sn},
#ifdef AIC_ENABLE_P2P
    {"wifi_p2p_start", cmd_wifi_p2p_start},
    {"wifi_p2p_stop", cmd_wifi_p2p_stop},
    {"wifi_p2p_auto_go", cmd_wifi_p2p_auto_go_start},
    {"p2p_echo_test", cmd_p2p_echo_test},
#endif
#ifdef RT_USING_WIFI
    {"wifi_ap_start", cmd_wifi_ap_start},
    {"wifi_ap_stop", cmd_wifi_ap_stop},
#endif

//    {"http_request", cmd_http_request},
#if CONFIG_WLAN
    {"wifi_connect_bssid", cmd_wifi_connect_bssid},
    {"wifi_info", cmd_wifi_info},
    {"wifi_ap", cmd_wifi_ap},
    {"wifi_reoder_scan", cmd_wifi_reorder_scan},
#if SCAN_WITH_SSID
    {"wifi_scan_with_ssid", cmd_wifi_scan_with_ssid},
    {"wifi_scan_with_multissid", cmd_wifi_scan_with_multiple_ssid},
#endif
    //{"iwpriv", cmd_wifi_iwpriv},
    //{"wifi_promisc", cmd_promisc},
#if (CONFIG_INCLUDE_SIMPLE_CONFIG)
    {"wifi_simple_config", cmd_simple_config},
#endif
#if CONFIG_WPS
#if CONFIG_ENABLE_WPS
    {"wifi_wps", cmd_wps},
#endif
#if defined(CONFIG_ENABLE_WPS_AP) && CONFIG_ENABLE_WPS_AP
    {"wifi_ap_wps", cmd_ap_wps},
#endif
#endif
#if CONFIG_CONCURRENT_MODE
    {"wifi_sta_ap", cmd_wifi_sta_and_ap},
#endif

    {"wifi_debug", cmd_debug},
#endif
#if CONFIG_LWIP_LAYER
    //{"app", cmd_app},
#if CONFIG_BSD_TCP
    {"tcp", cmd_tcp},
    {"udp", cmd_udp},
#endif
    {"ping", cmd_ping},
#endif
    {"wifi_suspend", cmd_suspend},
    {"wifi_resume", cmd_resume},
    {"wifi_wakeup", cmd_wifi_wakeup},
#if 0  /*it does't work normal and is for specific needs*/ //CONFIG_CUSTOMER_EE_REQUEST
    {"wifi_stop_ap", cmd_stop_ap},
    {"wifi_resume_ap", cmd_resume_ap},
#endif
#if CONFIG_SET_PRIORITY
    {"set_pri", cmd_set_priority},
#endif
#if CONFIG_CUSTOM_IE
    {"add_ie", cmd_add_ie},
    {"update_ie", cmd_update_ie},
    {"del_ie", cmd_del_ie},
#endif
    {"exit", cmd_exit},
    {"help", cmd_help}
};

static void cmd_help(int argc, char **argv)
{
    int i;

    DBG_APP_INF("cmds:\n");

    for (i = 0; i < sizeof(wifi_cli_cmd_list) / sizeof(wifi_cli_cmd_list[0]); i++)
    {
        DBG_APP_INF("    %s", wifi_cli_cmd_list[i].command);
    }
    DBG_APP_INF("\n");
}

#define MAX_ARGC    10

static int parse_cmd(char *buf, char **argv)
{
    int argc = 0;

    rtos_memset(argv, 0, sizeof(argv)*MAX_ARGC);
    while ((argc < MAX_ARGC) && (*buf != '\0'))
    {
        argv[argc] = buf;
        argc ++;
        buf ++;

        while ((*buf != ' ') && (*buf != '\0'))
            buf ++;

        while (*buf == ' ')
        {
            *buf = '\0';
            buf ++;
        }
        // Don't replace space
//        if(argc == 1){
//            if(strcmp(argv[0], "iwpriv") == 0){
//                if(*buf != '\0'){
//                    argv[1] = buf;
//                    argc ++;
//                }
//                break;
//            }
//        }
    }

    return argc;
}

char cmd_rx_buf[128];
rtos_semaphore wifi_cli_sema;

void wifi_cli_task(void *param)
{
    int i, argc, ret;
    char *cli_argv[MAX_ARGC];
    char temp_uart_buf[128];
    rtos_semaphore_create(&wifi_cli_sema, "cli_sema", 1, 0);
    DBG_APP_INF("start wifi_cli task\r\n");

    while (1)
    {
        ret = rtos_semaphore_wait(wifi_cli_sema, -1);
        if (!ret)
        {
            rtos_memcpy(temp_uart_buf, cmd_rx_buf, 100);
            if ((argc = parse_cmd(temp_uart_buf, cli_argv)) > 0)
            {
                int found = 0;

                for (i = 0; i < sizeof(wifi_cli_cmd_list) / sizeof(wifi_cli_cmd_list[0]); i ++)
                {
                    if (strcmp((const char *)cli_argv[0], (const char *)(wifi_cli_cmd_list[i].command)) == 0)
                    {
                        wifi_cli_cmd_list[i].function(argc, cli_argv);
                        found = 1;
                        break;
                    }
                }
                if (!found)
                    DBG_APP_ERR("unknown command '%s'", cli_argv[0]);
            }

            DBG_APP_INF("\r\n\n# ");
            cmd_rx_buf[0] = '\0';
            temp_uart_buf[0] = '\0';

        }
        else
        {
            DBG_APP_ERR("wifi cli sema wait err %d", ret);
        }
    }
}

int wifi_cli_init(void)
{
    rtos_task_handle task_handle;
    int ret;
    ret = rtos_task_create(wifi_cli_task, "wifi_cli_task", APP_WIFI_CLI_TASK,
                           app_wifi_cli_stack_size, NULL, app_wifi_cli_priority,
                           &task_handle);
    if (ret)
    {
        DBG_APP_ERR("wifi cli task create fail,%d\n", ret);
    }
    return ret;
}

int wifi_cli_handler(int argc, char **argv)
{
    int len = 0, cur_len = 0;
    rtos_memset(cmd_rx_buf, 0, 100);
    for (uint8_t i = 1; i < argc; i ++)
    {
        cur_len = strlen(argv[i]);
        rtos_memcpy(&cmd_rx_buf[len], argv[i], cur_len);
        cmd_rx_buf[len + cur_len] = ' ';
        len += cur_len + 1;
    }
    ASSERT_ERR(len < sizeof(cmd_rx_buf));
    rtos_semaphore_signal(wifi_cli_sema, false);
    return 0;
}

int wifi_cli_handler2(char *cmd)
{
    int len = 0, cur_len = 0;
    rtos_memset(cmd_rx_buf, 0, 100);
    cur_len = strlen(cmd);
    rtos_memcpy(&cmd_rx_buf[len], cmd, cur_len);
    cmd_rx_buf[len + cur_len] = ' ';
    len += cur_len + 1;
    ASSERT_ERR(len < sizeof(cmd_rx_buf));
    rtos_semaphore_signal(wifi_cli_sema, false);
    return 0;
}
#include "wifi_device.h"
rt_err_t rt_wifi_open(rt_device_t dev, rt_uint16_t oflag)
{
    return wifi_open();
}
rt_err_t rt_wifi_close(rt_device_t dev)
{

    return RT_EOK;
}

rt_err_t rt_wifi_control(rt_device_t dev, int cmd, void *args)
{
    int ret;
    switch (cmd)
    {
    case WIFI_CONTROL_CONNECT:
    {
        wifi_connect_t *con = (wifi_connect_t *)args;
        rt_kprintf("connect ssid=%s pwd=%s\n", con->ssid, con->pwd);
        rwnx_send_fhcustmsg_connect_req(CLI_RWNX_HW, con->ssid, con->pwd);
    }
    break;
    case WIFI_CONTROL_DISCONNECT:
    {
        rwnx_send_fhcustmsg_disconnect_req(CLI_RWNX_HW);
    }
    break;
    case WIFI_CONTROL_GET_STATUS:
    {
        struct fhcustmsg_wlan_status_cfm cfm;
        uint8_t *flag = (uint8_t *)args;
        ret = rwnx_send_fhcustmsg_wlan_status_req(CLI_RWNX_HW, &cfm);
        *flag = cfm.status;
        rt_kprintf("WIFI_CONTROL_GET_STATUS %d\n", *flag);
    }
    break;
    case WIFI_CONTROL_CLEAR_CFG:
    {
        struct fhcustmsg_sta_cfg_cfm cfm_1;
        ret = rwnx_send_fhcustmsg_sta_cfg_req(CLI_RWNX_HW, STA_CFG_REQ_OP_CLEAR, NULL, 0, &cfm_1);
    }
#ifdef RT_USING_PM
    case RT_DEVICE_CTRL_RESUME:
    {

    }
    break;
    case RT_DEVICE_CTRL_SUSPEND:
    {

    }
    break;
#endif
    }
    return RT_EOK;
}

#ifdef RT_USING_DEVICE_OPS
const static struct rt_device_ops wifi_ops =
{
    RT_NULL,
    rt_wifi_open,
    rt_wifi_close,
    RT_NULL,
    RT_NULL,
    rt_wifi_control,
};
#endif

void wifi_device_create(void)
{
    rt_device_t  wifi_dev = (rt_device_t)rt_malloc(sizeof(struct rt_device));
    if (wifi_dev)
    {
        wifi_dev->type = RT_Device_Class_Miscellaneous;
        wifi_dev->rx_indicate = RT_NULL;
        wifi_dev->tx_complete = RT_NULL;
#ifdef RT_USING_DEVICE_OPS
        wifi_dev->ops        = &wifi_ops;
#else
        wifi_dev->init       = RT_NULL;
        wifi_dev->open       = rt_wifi_open;
        wifi_dev->close      = rt_wifi_close;
        wifi_dev->read       = RT_NULL;
        wifi_dev->write      = RT_NULL;
        wifi_dev->control    = rt_wifi_control;
#endif
        wifi_dev->user_data = wifi_dev;

        rt_device_register(wifi_dev, "wifi_dev",
                           RT_DEVICE_FLAG_RDWR | RT_DEVICE_FLAG_REMOVABLE | RT_DEVICE_FLAG_STANDALONE);
    }
}
int rt_wifi_init(void)
{
    wifi_device_create();
    return 0;
}
INIT_APP_EXPORT(rt_wifi_init);

rt_err_t wifi_test_t(int argc, char **argv)
{
    rt_device_t dev = rt_device_find("wifi_dev");
    if (strcmp(argv[1], "open") == 0)
    {
        rt_device_open(dev, RT_DEVICE_FLAG_RDWR);
    }
    if (strcmp(argv[1], "status") == 0)
    {
        uint8_t status;
        rt_device_control(dev, WIFI_CONTROL_GET_STATUS, &status);
        rt_kprintf("%s %d %d\n", __func__, __LINE__, status);
    }
    if (strcmp(argv[1], "connect") == 0)
    {
        wifi_connect_t con;
        con.ssid = argv[2];
        con.pwd = argv[3];
        rt_device_control(dev, WIFI_CONTROL_CONNECT, &con);
    }
    if (strcmp(argv[1], "disconnect") == 0)
    {
        rt_device_control(dev, WIFI_CONTROL_DISCONNECT, NULL);
    }
    if (strcmp(argv[1], "cfg_clear") == 0)
    {
        rt_device_control(dev, WIFI_CONTROL_CLEAR_CFG, NULL);
    }
    return 0;
}
MSH_CMD_EXPORT(wifi_test_t, wifi stats);


