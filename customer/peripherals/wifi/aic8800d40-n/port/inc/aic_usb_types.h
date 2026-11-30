/*
 * Copyright (C) 2018-2025 AICSemi Ltd.
 *
 * All Rights Reserved
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Host-owned USB type definitions.
 * Provides USB constants without platform dependencies.
 *
 * Note: USB endpoint numbers and vendor/product IDs are not defined here.
 *   - Endpoint numbers are discovered at runtime by the platform USB
 *     subsystem (see Linux aicwf_usb.c::aicwf_parse_usb iterating the
 *     endpoint descriptors), so they must not be hard-coded.
 *   - Vendor/product IDs are supplied by the platform USB driver when
 *     registering (usb_device_id table), which is a platform-layer responsibility,
 *     not a generic host-header concern.
 *
 * USB_RX_BUF_COUNT/SIZE are defined in usb_co.h (paralleling sdio_co.h for SDIO), not repeated here.
 */

#ifndef _AIC_USB_TYPES_H_
#define _AIC_USB_TYPES_H_

#include <stdint.h>

/* USB TX aggregation limits (mirror SDIO defines) */
#define USB_TX_SLIST_MAX        136

/* USB scatter-gather list (parallel to sdio_sg_list) */
typedef struct
{
    void     *addr;
    uint32_t  len;
} usb_sg_list;

#endif /* _AIC_USB_TYPES_H_ */
