/*
 * Copyright (C) 2018-2024 AICSemi Ltd.
 *
 * All Rights Reserved
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Network port header: ops-dispatch macros.
 */

#ifndef NET_AL_H_
#define NET_AL_H_

#include "aic_netbuf.h"
#include "netif_def.h"

/* Common macros */
#define AICWF_WIFI_HDR          0
#define AICWF_WIFI_HDR_LEN      0

#ifndef CONFIG_LWIP
    typedef int             err_t;
#endif

extern struct aic_netif_dev netif_dev;

/* ---- Network abstraction — platform must implement ALL functions ---- */

/* Platform buffer functions */
void *aicwf_platform_net_buf_rx_alloc(uint32_t length);
void *aicwf_platform_net_buf_rx_desc(uint8_t *buffer);
void  aicwf_platform_net_buf_rx_free(void *ref);
void  aicwf_platform_net_buf_tx_free(void *ref);
/* [PLATFORM] RX zero-copy fallback: allocate a pbuf and copy eth_data into its payload, then return
 * the pbuf pointer (the host layer holds no lwip headers; the platform layer does alloc+copy).
 * Returns NULL on failure. Called by host-library rwnx_utils.c under CONFIG_RX_NOCOPY. */
void  *aicwf_platform_net_buf_rx_alloc_copy(const uint8_t *eth_data, uint32_t len);
/* [PLATFORM] Get the RX net buf pool data pointer (value returned by rx_alloc/rx_alloc_copy),
 * used by the fallback single-copy path to read the ethertype for EAPOL demux; returns NULL on failure */
uint8_t *aicwf_platform_net_buf_rx_data(void *ref);

/* [PLATFORM] nocopy TX (NET_IF_UAP_NCPYBUF=1): SDIO aggregation-stage copy hook.
 * A single-segment pbuf is memcpy'd directly; chained pbufs are scatter-copied per segment (the first segment includes the hostdesc area).
 * Called by host-library sdio_co.c, implemented in platform netif_port.c (needs lwip pbuf access). */
void  aicwf_platform_nocopy_aggr_copy(void *pmsg, const uint8_t *src,
                                      uint32_t len, uint8_t *dst);

#ifdef CONFIG_RX_NOCOPY
    /* [PLATFORM] RX zero-copy hook (CONFIG_RX_NOCOPY=1): build a custom pbuf pointing directly at the
    * Ethernet frame inside the SDIO/USB RX node buffer and hold a node reference; returns NULL on failure (caller falls back to
    * alloc+memcpy). Called by host-library fhost_rx.c / rwnx_utils.c, implemented in platform
    * netif_port.c (needs lwip custom pbuf support). */
    void  *aicwf_platform_rx_zero_copy(uint8_t *eth_data, uint32_t len, void *node);
    /* [PLATFORM] RX zero-copy deinit: clean up the custom pbuf header pool; must be called before freeing the node pool */
    void   aicwf_rx_zcopy_deinit(void);
#endif /* CONFIG_RX_NOCOPY */

/* Interface management */
int   aicwf_net_if_add(net_if_t *net_if, const uint32_t *ipaddr,
                       const uint32_t *netmask, const uint32_t *gw, void *vif);
int   aicwf_net_if_get_name(net_if_t net_if, char *buf, int len);
int   aicwf_net_if_get_wifi_idx(net_if_t net_if);
void  aicwf_net_if_up(net_if_t net_if);
void  aicwf_net_if_down(net_if_t net_if);
void  aicwf_net_if_set_default(net_if_t net_if);
void  aicwf_net_if_set_ip(net_if_t net_if, uint32_t ip, uint32_t mask, uint32_t gw);
int   aicwf_net_if_get_ip(net_if_t net_if, uint32_t *ip, uint32_t *mask, uint32_t *gw);
void  aicwf_net_if_update_mac(net_if_t net_if);
/* Reclaim all pool netifs and clear the slots back to the pool; called by fhost_deinit (fixes slot leaks on re-init) */
void  aicwf_net_if_release_all(void);
int   aicwf_net_init(void);
void  aicwf_net_deinit(void);
void  aicwf_net_predeinit(void);
uint8_t aicwf_net_if_is_up(net_if_t net_if);
void  aicwf_netif_mode_switch(uint8_t mode);
uint8_t aicwf_net_if_dhcp_done(uint8_t act);
void  aicwf_net_if_plat_init(void);
net_if_t aicwf_net_if_get(uint8_t index);
/* Find the platform netif slot associated with a host virtual-interface index. */
net_if_t aicwf_net_if_from_vif_idx(int vif_idx);

/* Buffer management */
net_buf_tx_t *aicwf_net_buf_tx_alloc(const uint8_t *payload, uint32_t length);
void  aicwf_net_buf_tx_free(net_buf_tx_t *buf);
uint8_t *aicwf_net_buf_rx_alloc(uint32_t length);
void  aicwf_net_buf_rx_free(void *msg);
bool  aicwf_net_buf_tx_free_list_is_full(void);

/* Data path */
int   aicwf_tx_eth_data_process(uint8_t *data, uint32_t len, void *msg);
/* Send on a specific interface (net_if is passed through from lwIP linkoutput; per-vif routing in concurrent mode;
 * NULL falls back to vif0) */
int   aicwf_tx_eth_data_process_if(net_if_t net_if, uint8_t *data, uint32_t len, void *msg);
int   aicwf_rx_eth_data_process(uint8_t *pdata, uint16_t len, net_if_t netif,
                                void *lwip_msg, uint8_t is_reord);

/* DHCP */
int   aicwf_net_dhcp_start(net_if_t net_if);
void  aicwf_net_dhcp_stop(net_if_t net_if);
int   aicwf_net_dhcp_start_status(void);
int   aicwf_net_dhcp_release(net_if_t net_if);
int   aicwf_net_dhcp_address_obtained(net_if_t net_if);
#if LWIP_DHCPS
    void  aicwf_net_if_dhcp_server_start(net_if_t net_if);
    void  aicwf_net_if_dhcp_server_stop(net_if_t net_if);
#endif

/* DNS */
int   aicwf_net_set_dns(uint32_t dns_server);
int   aicwf_net_get_dns(uint32_t *dns_server);

/* TCP ACK filter */
#ifdef CONFIG_FILTER_TCP_ACK
    int   aicwf_tx_eth_data_no_tcpack_process(uint8_t *data, uint32_t len, void *msg);
#endif

/* IP config */
uint32_t aicwf_net_if_get_tousedip(void);
void     aicwf_net_if_set_tousedip(uint32_t ip);
uint32_t aicwf_net_if_get_netmask(void);
void     aicwf_net_if_set_netmask(uint32_t netmask);

#endif /* NET_AL_H_ */
