/*
 * Copyright (C) 2018-2024 AICSemi Ltd.
 *
 * All Rights Reserved
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef _WIFI_API_H_
#define _WIFI_API_H_

#include "aic_co_list.h"
#include "userconfig.h"
#include "wifi_def.h"
#include "wifi_driver_event.h"
#include "aic_cfg.h"

#define MACADDR_LEN 6
struct macaddr
{
    uint16_t array[MACADDR_LEN / 2];
};

struct aic_sta_info
{
    struct aic_co_list_hdr list_hdr;
    uint8_t inst_nbr;
    uint8_t staid;
    bool valid;
    struct macaddr mac_addr;
    uint32_t last_active_time_us;
};

#define MAX_CHANNELS    14 // 2.4G
typedef struct _aic_config_scan_chan
{
    uint16_t action;
    uint16_t band;
    uint16_t total_chan;
    uint8_t  chan_num[MAX_CHANNELS];
} aic_config_scan_chan;

/* Regulatory domain channel rule: chan_cnt channels starting at first_chan, step 1 on 2.4G / 4 on 5G
 * (band is derived from first_chan: <=14 means 2.4G).
 * flags: bit0=CHAN_NO_IR (no transmit), bit2=CHAN_RADAR (DFS radar channel) */
typedef struct _aic_wifi_regrule
{
    uint8_t first_chan;
    uint8_t chan_cnt;
    int8_t  power;
    uint8_t flags;
} aic_wifi_regrule_t;

/* Regulatory domain (country code + rule table); layout matches the host internal wifi_regdom_t */
typedef struct _aic_wifi_regdom
{
    char cc[3];                    /* country code (2 chars + '\0') */
    uint8_t reg_rules_cnt;         /* rule count 1..6 */
    aic_wifi_regrule_t reg_rules_arr[6];
} aic_wifi_regdom_t;

#define MAX_AP_COUNT 64

/* SSID max 32 bytes (802.11) + 1 byte '\0' terminator */
#define WIFI_MAX_SSID_LEN 32

/* Auth/encryption of scanned APs (@ref wifi_ap_info_t.auth_mode) */
typedef enum
{
    AIC_WIFI_AUTH_NONE = 0,     /* Open system (no encryption) */
    AIC_WIFI_AUTH_WEP,          /* Shared key (WEP) */
    AIC_WIFI_AUTH_WPA_PSK,      /* WPA-PSK */
    AIC_WIFI_AUTH_WPA2_PSK,     /* WPA2-PSK */
    AIC_WIFI_AUTH_WPA3_SAE,     /* WPA3-SAE */
    AIC_WIFI_AUTH_WPA2_WPA3,    /* WPA2/WPA3 mixed (PSK+SAE) */
    AIC_WIFI_AUTH_OTHER,        /* 802.1X enterprise/other */
} aic_wifi_auth_mode_e;

typedef struct wifi_ap_info
{
    unsigned char   ssid[WIFI_MAX_SSID_LEN + 1];    /* SSID, always '\0'-terminated; placeholder for hidden APs */
    unsigned char   ssid_len;                       /* Actual SSID length; hidden AP = 0 */
    unsigned char   bssid[6];
    unsigned int    channel;
    unsigned int    rssi;
    unsigned char   auth_mode;                      /* Auth/encryption mode @ref aic_wifi_auth_mode_e */
} wifi_ap_info_t;

typedef struct _wifi_ap_list
{
    unsigned short  ap_count;
    wifi_ap_info_t ap_info[MAX_AP_COUNT];
} wifi_ap_list_t;

/* STA connected AP info (returned by aic_wifi_get_sta_connected_ap_info)
 * Platform-side visible copy; host-dependent types are redefined locally with the
 * same layout so platform code does not include host headers at build time. */
struct aic_connected_ap_info_t
{
    /// SSID
    uint8_t ssid[32];

    /// BSSID (6 bytes, equivalent to host struct mac_addr)
    uint8_t bssid[6];

    /// Frequency of the operational channel in Hz
    uint16_t freq;

    uint8_t width;

    uint8_t band;

    // 0:bg, 1:n/ac, 2:ax
    uint8_t format;

    // unit: bps
    uint32_t max_rate;
    /// Supported AKM (bit-field of @ref mac_akm_suite)
    uint32_t akm;
    /// Group cipher (bit-field of @ref mac_cipher_suite)
    uint16_t group_cipher;
    /// Pairwise cipher (bit-field of @ref mac_cipher_suite)
    uint16_t pairwise_cipher;
};

struct aic_mm_set_acs_txop_req
{
    uint32_t hwconfig_id;
    uint16_t txop_bk;
    uint16_t txop_be;
    uint16_t txop_vi;
    uint16_t txop_vo;
};

struct aic_mm_set_channel_access_req
{
    uint32_t hwconfig_id;
    uint32_t edca[4];
    uint8_t  vif_idx;
    uint8_t  retry_cnt;
    uint8_t  rts_en;
    uint8_t  long_nav_en;
    uint8_t  cfe_en;
    uint8_t  rc_retry_cnt[3];
    int8_t  ccademod_th;
};

struct aic_mm_set_cca_threshold_req
{
    uint32_t hwconfig_id;
    uint8_t  auto_cca_en;
    int8_t  cca20p_rise_th;
    int8_t  cca20s_rise_th;
    int8_t  cca20p_fall_th;
    int8_t  cca20s_fall_th;
};

typedef enum aic_wifi_mac_status
{
    WIFI_STA_STATUS_DISCONNECTED,
    WIFI_STA_STATUS_CONNECTED,
} aic_wifi_mac_status_e;

typedef void (*aic_wifi_status_get_func)(aic_wifi_mac_status_e st);

/* wpa state machine old/new passthrough callback (separate set; app/platform opt-in):
 * host-side wpas_notify_state_changed passes the raw state pair on every transition;
 * values are the wpa_supplicant wpa_states enum (DISCONNECTED=0, INTERFACE_DISABLED=1,
 * INACTIVE=2, SCANNING=3, AUTHENTICATING=4, ASSOCIATING=5, ASSOCIATED=6,
 * 4WAY_HANDSHAKE=7, GROUP_HANDSHAKE=8, COMPLETED=9),
 * combo judgment is up to the implementer.
 * reason is the latest 802.11 disconnect reason code (stored by EVENT_DISASSOC/DEAUTH,
 * only meaningful when new_state=DISCONNECTED(0); stale value otherwise). */
typedef void (*aic_wifi_wpa_state_notify_func)(int old_state, int new_state, int reason);

/* Read chip info (chipid etc.) into the info buffer; size per the chip datasheet */
void aic_get_chip_info(uint8_t *info);

/* Return FW version string (driver-internal static buffer; do not free/modify it) */
uint8_t *aic_get_fw_ver(void);

/* Single-library mode: always declared; runtime chipid check (valid on DC/DW only, else 0) */
uint32_t aic_get_dpd_result(void);

/* Copy the driver software version into ver (format "NV1.1.6 STA AP P2P g<hash> <date>",
 * includes the baseline driver git hash/date; ver buffer should be >= 40 bytes) */
void aic_wifi_sw_version(char *ver);

/* Adapter test flag write/read (internal debug use) */
void aic_set_adap_test(int value);
int aic_get_adap_test(void);
void aic_set_fwlog_test(int value); /* DC/DW only: set by the shut flow, applied once to set_stack_start.fwtrace_redir */
int aic_get_fwlog_test(void);

/* WiFi driver init: bus/firmware load/driver task creation
 * mode: initial WIFI_MODE_* mode; param: opaque platform-private parameter
 * return: >=0 success (net_id for netif association), -1 failure */
int aic_wifi_init(int mode, void *param);

/* WiFi driver deinit: release all driver resources (task/VIF/socket)
 * Note: platform must first unregister the event bus outlet (aic_wifi_event_register(NULL)) */
void aic_wifi_deinit(int mode);

/* Current WiFi mode read/write (WIFI_MODE_*: STA/AP/APSTA/P2P/APP2P) */
int aic_wifi_mode_get(void);
void aic_wifi_mode_set(int mode);

/* Frequency (MHz) <-> channel conversion (band: 0=2.4G, 1=5G) */
int aic_wifi_phy_freq_to_channel(uint8_t band, uint16_t freq);
uint16_t aic_wifi_phy_channel_to_freq(uint8_t band, int channel);

/* Full-channel scan (async trigger; fetch results via aic_wifi_getscan when done)
 * return: 0 triggered, negative on failure */
int aic_wifi_scan(void);

/* Directed scan: probe only the given SSID (hidden AP lookup)
 * return: 0 success, -1 invalid argument/link failure */
int aic_wifi_super_scan(uint8_t *ssid);

/* Get latest scan results into ap_list (64-entry AP table; allocate statically) */
void aic_wifi_getscan(wifi_ap_list_t *ap_list);

/* Fixed-rate TX config (test only; argc must be >= 4)
 * argv[0]=mcs index 0-11, argv[1]=bandwidth 0-20M/1-40M,
 * argv[2]=GI 0-800ns/1-400ns, argv[3]=format 0-bg/2-HT/4-VHT/5-HE_SU */
int aic_wifi_fixrate(int argc, int argv[]);

/* Read chip temperature (degC) into temp; 0 success, negative FW request failed */
int aic_wifi_get_temp(int32_t *temp);

/* D80X2 only: get dual-antenna RSSI (ant0/ant1); non-X2 chips return an error */
int aic_wifi_get_two_ant_rssi(int8_t *ant0, int8_t *ant1);

/* TX power level config: v2 DW only / v3 D80/D80N only (dispatched by chipid at
 * runtime; other models ignore it and return 0) */
int aic_wifi_send_txpwr_lvl_req(aic_txpwr_lvl_conf_v2_t *txpwrlvl);
int aic_wifi_send_txpwr_lvl_v3_req(aic_txpwr_lvl_conf_v3_t *txpwrlvl);

/* Vendor hwconfig parameter download (structs defined above):
 * EDCA TXOP / channel access (EDCA params/retry/RTS) / CCA threshold */
int aic_wifi_set_acs_txop_param(struct aic_mm_set_acs_txop_req *req);
int aic_wifi_set_channel_access_param(struct aic_mm_set_channel_access_req *req);
int aic_wifi_set_cca_threshold_param(struct aic_mm_set_cca_threshold_req *req);

/* AMPDU aggregation: en=1 disables it, id=target sta_idx (MM_SET_AGG_DISABLE_REQ) */
int aic_wifi_set_agg(unsigned char en, unsigned char id);

/* Configure the scan channel set (up to 14 channels on 2.4G) */
int aic_channel_set(aic_config_scan_chan *config_scan_chan);

/* Update the channel configuration from a regulatory domain (country code + rule table) and push it to FW
 * (demo tables live in the platform cmd implementation) */
int aic_wifi_regdom_set(const aic_wifi_regdom_t *regdom);

/* Read the actual RX/TX data frame rate (FW-instant value; 0 when not connected) */
uint32_t aic_wifi_rx_data_rate_get(void);
uint32_t aic_wifi_tx_data_rate_get(void);

/*
 * FW log sev_filter thresholds (FW-internal LMAC DBG convention, matching the
 * Linux fw_dbg "DBG:XXX" token table; unrelated to host print levels in aic_log.h)
 */
#define AIC_FW_SEV_NONE  0   /* FW log off */
#define AIC_FW_SEV_CRT   1
#define AIC_FW_SEV_ERR   2
#define AIC_FW_SEV_WRN   3
#define AIC_FW_SEV_INF   4
#define AIC_FW_SEV_VRB   5

/*
 * FW log mod_filter module bit constants (FW-internal LMAC modules, matching
 * the Linux "MOD:XXX" token table; unrelated to host AIC_MOD_* in aic_log.h)
 */
#define AIC_FW_MOD_ALL   0xFFFFFFFFu
#define AIC_FW_MOD_KE    (1u << 0)   /* Kernel */
#define AIC_FW_MOD_DBG   (1u << 1)   /* DBG framework */
#define AIC_FW_MOD_IPC   (1u << 2)   /* IPC communication */
#define AIC_FW_MOD_DMA   (1u << 3)   /* DMA */
#define AIC_FW_MOD_MM    (1u << 4)   /* MAC management */
#define AIC_FW_MOD_TX    (1u << 5)   /* TX path */
#define AIC_FW_MOD_RX    (1u << 6)   /* RX path */
#define AIC_FW_MOD_PHY   (1u << 7)   /* PHY/RF */

/* FW log modules enabled at boot by default (DBG/DMA/MM/TX/RX/PHY, no KE/IPC) */
#define AIC_FW_MOD_DEFAULT  (AIC_FW_MOD_DBG | AIC_FW_MOD_DMA | AIC_FW_MOD_MM | \
                             AIC_FW_MOD_TX  | AIC_FW_MOD_RX  | AIC_FW_MOD_PHY)

/*
 * FW log filter config (maps to Linux driver debugfs fw_dbg, sends DBG_SET_xxx_FILTER_REQ);
 * aic_wifi_set_lp_level(0, 1) must open the master gate first.
 *
 * mod_filter module bitmap (maps to Linux "MOD:XXX" tokens):
 *   bit0=KE bit1=DBG bit2=IPC bit3=DMA bit4=MM bit5=TX bit6=RX bit7=PHY
 *   0xFFFFFFFF = ALL
 * sev_filter severity threshold (maps to Linux "DBG:XXX" tokens; logs >= threshold only):
 *   values see AIC_FW_SEV_xxx macros
 *
 * Log reception: fhost_rx() handles bus Host-Type 0x13 (CFG_PRINT) and prints "[FW] xxx".
 */
int aic_wifi_fw_log_set_mod_filter(uint32_t mod_filter);
int aic_wifi_fw_log_set_sev_filter(uint32_t sev_filter);

/*
 * FW log return channel master switch (matches Linux priv_cmd "fwlog_switch <0|1>"):
 * enable=1 redirects FW logs to the host (bus Host-Type 0x13 CFG_PRINT channel);
 * this gates log return; the (mod/sev) filters only select already-produced logs.
 */
int aic_wifi_fwlog_switch(uint32_t enable);

/*
 * One-shot FW log enable: return channel switch + lp_level master gate + mod/sev filters
 * Passing 0 for mod_filter/sev_filter skips that item (keeps the FW current value)
 * Typical use: aic_wifi_fw_log_enable(0xFFFFFFFF, AIC_FW_SEV_INF)  // all modules + >=INF
 */
int aic_wifi_fw_log_enable(uint32_t mod_filter, uint32_t sev_filter);

/* Host event bus outlet (whoever implements it registers it): platform registers
 * its own outlet after aic_wifi_init succeeds and unregisters before deinit; the
 * host library references no platform symbols and drops events at zero cost when
 * unregistered; aic_wifi_event_ind is the NULL-guarded host emitter (no direct ptr). */
void aic_wifi_event_register(aic_wifi_event_cb cb);
void aic_wifi_event_ind(AIC_WIFI_EVENT enEvent, aic_wifi_event_data *enData);

#ifdef CONFIG_STATION
    /* Limit the scan rounds for reconnect (0 = unlimited) */
    void aic_wifi_scan_limit_set(uint8_t limit);
    uint8_t aic_wifi_scan_limit_get(void);

    /* Connect to a specific BSSID (6 bytes; reset to all zeros before start to clear) */
    void aci_wifi_set_sta_connect_bssid(uint8_t *addr);

    /* Deep-sleep params: listen_interval in beacons; dont_wait_bcmc=1 skips multicast wait */
    void aic_wifi_set_deepsleep_param(unsigned int listen_interval, unsigned int dont_wait_bcmc);

    /* FW power-save level: 0 = no power save (performance first; FW logs need 0), larger
    * = more savings; disable_filter=1 disables FW beacon filtering; 0 ok, negative fail */
    int aic_wifi_set_lp_level(uint8_t lp_level, uint8_t disable_filter);

    /* STA two-state result callback: CONNECTED is reported after the FW port is
    * authorized, DISCONNECTED after FW disconnection handling (NULL ignores) */
    void aic_wifi_sta_status_cb_set(aic_wifi_status_get_func func);

    /* wpa 10-state progress callback: values are the wpa_states enum (DISCONNECTED=0...
    * COMPLETED=9), see aic_wifi_wpa_state_notify_func above (NULL ignores registration) */
    void aic_wifi_wpa_state_notify_cb_set(aic_wifi_wpa_state_notify_func func);

    /* Start STA and connect to the given AP (blocks until association+handshake or timeout)
    *
    * ssid:       target SSID ('\0'-terminated, max 32 bytes)
    * pw:         password ('\0'-terminated); NULL/empty for open networks;
    *             WEP key as 5/13-byte ASCII or 10/26-byte hex
    * timeout_ms: BIT0 is the WEP flag (set forces key_mgmt NONE),
    *             remaining bits are the connect timeout in ms, 0 = default 30000
    *
    * return: 0 = success
    *         -1 = mode gate rejected (current mode is not STA/APSTA) or control link open failed
    *         -2 = STA VIF type switch failed
    *         -4 = netif lookup failed
    *         -7 = association failed (AP not found/auth failed/timeout)
    *         -9 = STA already connected (call aic_wifi_stop_sta first)
    *         -12 = SoftAP/P2P GO running; single radio has no MCC, stop the peer first */
    int aic_wifi_start_sta(uint8_t *ssid, uint8_t *pw, int timeout_ms);

    /* STA stop: idempotent cleanup of WPA/VIF/DHCP/netif and shared task resources
    * (including residual control plane after passive disconnect); returns 0 if stopped */
    int aic_wifi_stop_sta(void);

    /* STA link status: 1 = connected, 0 = not connected */
    int aic_wifi_get_sta_status(void);

    /* RSSI of the associated AP (dBm, measured from data frames; 0 when not connected) */
    int8_t aic_wifi_ap_rssi_get(void);

    /* Connected AP info (SSID/BSSID/band/rate/cipher suites etc.); NULL when not connected */
    struct aic_connected_ap_info_t *aic_wifi_get_sta_connected_ap_info(void);
#endif

#ifdef CONFIG_SOFTAP
    /* Start SoftAP (blocks until beacon ready)
    * Only allowed in AP/APSTA/APP2P modes; return: >=0 success (net_id), -1 rejected/failed
    * In APSTA concurrency SoftAP follows the STA channel automatically */
    int aic_wifi_start_ap(struct aic_ap_cfg *cfg);

    /* Stop SoftAP: idempotent (returns 0 if stopped); keeps the peer mode in APSTA/APP2P */
    int aic_wifi_stop_ap(void);

    /* SoftAP status (AIC_WIFI_AP_xxx: IDLE/STARTED/FAILED etc.) */
    int aic_wifi_get_ap_status(void);

    /* fhost vif index of SoftAP (0 for single AP, 2 in APSTA/APP2P); -1 if no AP */
    int aic_wifi_get_ap_vif_idx(void);

    /* SoftAP power-save level (AP_PS_CLK_1~5, higher = more savings); -1 if invalid */
    int aic_wifi_set_ps_lvl(int lvl);

    /* Black/white list management (get fhost_vif_idx via aic_wifi_get_ap_vif_idx):
    * add = add a MAC, clear = clear, get = export list (MAC array, list_len in bytes) */
    int aic_wifi_clear_blacklist(int fhost_vif_idx);
    int aic_wifi_clear_whitelist(int fhost_vif_idx);
    int aic_wifi_add_blacklist(int fhost_vif_idx, struct macaddr *macaddr);
    int aic_wifi_add_whitelist(int fhost_vif_idx, struct macaddr *macaddr);
    int aic_wifi_get_blacklist(int fhost_vif_idx, uint8_t *list, int *list_len);
    int aic_wifi_get_whitelist(int fhost_vif_idx, uint8_t *list, int *list_len);

    /* MAC ACL mode: 0 = off, 1 = blacklist, 2 = whitelist */
    int aic_ap_macaddr_acl(int fhost_vif_idx, uint8_t acl);

    /* Format the associated STA list as "[i]=xx:xx:xx id:n" (overwrites str entry by entry) */
    void aic_wifi_get_stalist2str(char *str);

    /* Associated STA count / list / RSSI for addr (6-byte MAC; 0/NULL when no AP) */
    uint8_t aic_ap_get_associated_sta_cnt(void);
    void *aic_ap_get_associated_sta_list(void);
    int8_t aic_ap_get_associated_sta_rssi(uint8_t *addr);

    /* SoftAP current operating channel (effective value once ACS selects it) */
    int8_t aic_ap_get_acs_start_channel(void);

    /* WPS registration flow: pbc/pin/disable/cacel (legacy spelling)/config_methods */
    int aic_ap_wps_pbc(int fhost_vif_idx);
    int aic_ap_wps_pin(int fhost_vif_idx, char *pin);
    int aic_ap_wps_disable(int fhost_vif_idx);
    int aic_ap_wps_cacel(int fhost_vif_idx);
    int aic_ap_wps_config_methods(char *methods);

    /* Intra-AP STA isolation (1 = on: associated STAs cannot reach each other) */
    int aic_ap_isolate_get(void);
    void aic_ap_isolate_set(int value);
#endif

#ifdef CONFIG_P2P_SUPPORT
    /* Start P2P GO (blocks until GROUP_ADD completes; set P2P/APP2P via wifi_switch_mode first)
    * cfg: SSID/password/band/channel/ACS etc.; return: 0 success, -1 rejected/failed
    * In APP2P concurrency the GO follows the SoftAP channel automatically */
    int aic_wifi_start_p2p(struct aic_p2p_cfg *cfg);

    /* Stop P2P: idempotent (returns 0 if not started); keeps SoftAP mode in APP2P */
    int aic_wifi_stop_p2p(void);

    /* P2P status (AIC_WIFI_P2P_xxx) */
    int aic_wifi_get_p2p_status(void);
#endif

#endif /* _WIFI_API_H_ */
