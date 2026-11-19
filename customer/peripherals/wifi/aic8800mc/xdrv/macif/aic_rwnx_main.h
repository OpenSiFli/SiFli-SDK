/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef _AIC_RWNX_MAIN_H_
#define _AIC_RWNX_MAIN_H_

#define AP_SSID_BUF_MAX             33
#define AP_PSWD_BUF_MAX             64
#define HTTP_URI_BUF_MAX            256

// aic work mode status
enum AIC_MODE_STATUS
{
    AIC_MODE_IDLE,          // AIC doesn't connect AP and start AP
    AIC_MODE_WLAN,          // AIC connect to AP
    AIC_MODE_AP_CONFIG,     // AIC start ap to config network
    AIC_MODE_AP_DIRECT,     // AIC start ap to transfer data between host and AIC
};

// wlan connect status about mcu
enum WLAN_STATUS
{
    WLAN_DISCONNECT,        // AIC-STA hasn't connected AP
    WLAN_CONNECTED,         // AIC-STA has connected AP
    WLAN_SCANNING,
    WLAN_CONNECTING,
};

// wlan connect failure result
enum WLAN_CONN_FAIL_RESULT
{
    WLAN_CONN_FAIL,         // AIC-STA failed to connect AP
    WLAN_PSWD_WRONG,        // AIC-STA failed to connect AP since passward wrong
};

// fhostif custom message connect req
struct fhcustmsg_connect_req
{
    uint8_t ssid[AP_SSID_BUF_MAX];
    uint8_t pw[AP_PSWD_BUF_MAX];
};

struct fhcustmsg_connect_result_cfm
{
    int8_t status;
    uint8_t ussid[AP_SSID_BUF_MAX];
};

struct fhcustmsg_connect_ind
{
    uint8_t ussid[AP_SSID_BUF_MAX];
    int8_t  rssi;
    uint32_t ip;
    uint32_t mk;
    uint32_t gw;
    uint32_t dns1;
    uint32_t dns2;
    uint8_t  bssid[6];
    uint8_t  pw[AP_PSWD_BUF_MAX];
    uint32_t akm;
};

struct fhcustmsg_disconnect_ind
{
    int8_t status;
    uint8_t ussid[AP_SSID_BUF_MAX];
};

struct fhcustmsg_set_mac_req
{
    uint8_t mac_addr[6];
};

struct fhcustmsg_mac_addr_cfm
{
    uint8_t mac_addr[6];
};

struct fhcustmsg_wlan_status_cfm
{
    uint8_t status;
    int8_t  rssi;
    uint8_t ussid[AP_SSID_BUF_MAX];
    uint32_t ip;
    uint32_t mk;
    uint32_t gw;
    uint32_t dns1;
    uint32_t dns2;

    uint16_t freq;
    uint8_t width;
    uint8_t band;
    // 0:bg, 1:n/ac, 2:ax
    uint8_t format;
    // unit: bps
    uint32_t max_rate;

    uint8_t  bssid[6];
    uint8_t  pw[AP_PSWD_BUF_MAX];
    uint32_t akm;
};

struct fhcustmsg_scan_wifi_result_cfm
{
    //uint8_t  scan_num;
    int8_t   rssi;
    uint8_t  bssid[6];
    uint8_t  ssid[AP_SSID_BUF_MAX];
    uint32_t akm;
    int      channal;
} __packed;

enum STA_CFG_REQ_OP
{
    STA_CFG_REQ_OP_GET_LIST,
    STA_CFG_REQ_OP_SET,
    STA_CFG_REQ_OP_DELETE,
    STA_CFG_REQ_OP_CLEAR,
};

struct fhcustmsg_sta_cfg_req
{
    uint32_t op;
    uint8_t  enable;
    uint8_t  bssid[6];
    uint8_t  ssid[AP_SSID_BUF_MAX];
};

struct sta_info
{
    uint8_t enable;
    uint8_t ssid[AP_SSID_BUF_MAX];
    uint8_t pw[AP_PSWD_BUF_MAX];
    uint32_t akm;
};

struct fhcustmsg_sta_cfg_cfm
{
    int8_t status;
    int8_t count;
    struct sta_info sta_info[8];
};

// SN (serial number) written to the WiFi chip's user-data flash sector.
// SN_LEN must match the firmware side (aic8800-sdk wifi/hostif/fhostif_cmd.h).
#ifndef SN_LEN
    #define SN_LEN      32
#endif
struct fhcustmsg_set_sn_req
{
    uint8_t sn[SN_LEN];
};

struct fhcustmsg_set_sn_cfm
{
    int8_t status;
};

// Read SN: the REQ carries no payload; the CFM returns the SN that the WiFi chip
// read back from its user-data flash sector.
struct fhcustmsg_get_sn_cfm
{
    int8_t status;
    uint8_t sn[SN_LEN];
};

// P2P (WiFi Direct) message structures

struct fhcustmsg_start_p2p_req
{
    uint8_t band;                      // 0: 2.4G, 1: 5G
    uint8_t ssid[AP_SSID_BUF_MAX];     // P2P GO SSID (e.g. "DIRECT-xx")
    uint8_t pw[AP_PSWD_BUF_MAX];       // P2P GO passphrase
};

// P2P status indication (matches firmware's struct custom_msg_ap_status_cfm format)
struct fhcustmsg_p2p_status_ind
{
    uint8_t  status;                   // 0: P2P GO stopped, 1: P2P GO started
    uint32_t ip;                       // P2P GO IP address
    uint32_t gw;                       // Gateway (same as IP in P2P GO mode)
    uint32_t mask;                     // Subnet mask
};

// AP/P2P GO client association indication (matches firmware's struct custom_msg_ap_assoc_sta_ind)
struct fhcustmsg_ap_assoc_sta_ind
{
    uint8_t sta_addr[6];               // Client MAC address
};

// AP status (matches firmware's enum AP_STATUS)
enum AP_STATUS
{
    AIC_AP_START,                      // AIC AP is START
    AIC_AP_CLOSE,                      // AIC AP is CLOSE
};

// softap start request (matches firmware's struct custom_msg_start_ap_req)
struct fhcustmsg_start_ap_req
{
    uint8_t band;                      // 0: 2.4G, 1: 5G
    uint8_t ssid[AP_SSID_BUF_MAX];
    uint8_t pw[AP_PSWD_BUF_MAX];
};

// softap start indication (matches firmware's struct custom_msg_ap_status_cfm)
struct fhcustmsg_ap_status_ind
{
    uint8_t  status;                   // AP_STATUS: AIC_AP_START / AIC_AP_CLOSE
    uint32_t ip;                       // AP IP address
    uint32_t gw;                       // Gateway (same as IP in softap mode)
    uint32_t mask;                     // Subnet mask
};

// AP data path mode reported by CUSTOM_MSG_CHANGE_AP_MODE_CFM
enum AIC_AP_MODE
{
    AIC_AP_MODE_CONFIG = 2,            // firmware runs the AP network stack (own DHCP server)
    AIC_AP_MODE_DIRECT = 3,            // AP data bridged between host and firmware
};

struct fhcustmsg_change_ap_mode_cfm
{
    int8_t status;                     // enum AIC_AP_MODE
};

#endif /* _AIC_RWNX_MAIN_H_ */
