/*
 * Copyright (C) 2018-2024 AICSemi Ltd.
 *
 * All Rights Reserved
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Unified net_buf_tx_t definition.
 *
 * This is the SINGLE canonical definition of net_buf_tx_t.
 *
 * It lives in a standalone, minimal-dependency header so that:
 *   - netif_port.h   (port/inc/)  can reference net_buf_tx_t / net_if_t
 *   - netif_def.h    (drv_api/inc/) can alias it to TCPIP_PACKET_INFO_T
 *
 * None of these three files need circular-include guards anymore —
 * they simply #include "aic_netbuf.h" unconditionally.
 *
 * The struct layout is pointer-compatible with TCPIP_PACKET_INFO_T
 * (defined in netif_def.h for internal use).
 */

#ifndef _AIC_NETBUF_H_
#define _AIC_NETBUF_H_

#include "aic_porting_types.h"

typedef void *net_if_t;  /* opaque network interface handle */

typedef struct net_buf_tx
{
    uint8_t *data_ptr;
    uint32_t data_len;
    uint32_t pkt_type;
    uint32_t net_id;
    void    *frag_next;  /* [PLATFORM] nocopy TX (NET_IF_UAP_NCPYBUF=1): pbuf chain pointer,
                            passed through to SDIO aggregate scatter copy; always NULL in copy mode */
#ifdef CONFIG_SDIO_ADMA
    /* In ADMA mode the platform provides the TX buffer as one "whole-block
     * allocation + alignment": data_ptr points to the aligned payload, the block
     * start address (used for free) is recorded here, and netif_port.c's
     * aicwf_net_buf_tx_free() passes it to aicwf_rtos_free(). Same semantics as
     * TCPIP_PACKET_INFO_T.data_oprt in drv_api/inc/netif_def.h; without this field the ADMA branch of netif_port.c fails to build (#136 no field). */
    uint8_t *data_oprt;
#endif
} net_buf_tx_t;

#endif /* _AIC_NETBUF_H_ */
