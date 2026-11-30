/*
 * Copyright (C) 2018-2025 AICSemi Ltd.
 *
 * All Rights Reserved
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * USB port header: platform USB interface declarations.
 *
 * Architecture (mirrors the SDIO side sdio_co.c ↔ sdio_port.c split):
 *
 *   ┌──────────────────────────────────────────────────────────┐
 *   │ Upper layer (wifi_if / fhost_tx / fhost_rx)              │
 *   │   Calls aicwf_hal_* (hal_co.c)                           │
 *   └────────────────────────┬─────────────────────────────────┘
 *                            │ #ifdef CONFIG_USB_SUPPORT
 *   ┌────────────────────────┴─────────────────────────────────┐
 *   │ CO layer (usb_co.c) - protocol logic                     │
 *   │   msg framing / TX aggregation / RX parse / flow control │
 *   │   Calls Port layer via APIs below (CO -> Port down)      │
 *   │   Provide RX/TX completion via callbacks (Port -> CO up) │
 *   └────────────────────────┬─────────────────────────────────┘
 *                            │
 *   ┌────────────────────────┴─────────────────────────────────┐
 *   │ Port layer (usb_port.c) - platform specific              │
 *   │   URB submission / URB pool mgmt / endpoint parsing      │
 *   │   URB complete callback -> aicwf_usb_rx_complete         │
 *   └──────────────────────────────────────────────────────────┘
 *
 * Unlike the Linux reference driver (aicwf_usb.c), USB has no SDIO concepts:
 *   - CMD52/CMD53 register access (USB uses bulk URBs)
 *   - claim_host/release_host (USB has no SDIO host concept)
 *   - readsb/writesb (USB uses URB bulk in/out)
 *   - release_ep2 (frees SDIO function 2; not applicable to USB)
 *   - host_enable_isr/set_irq_handler/interrupt_init/isr (USB uses URB completion)
 *
 * The platform must implement the following functions (when CONFIG_USB_SUPPORT is on).
 * See platform/hal/usb_port.c for the stub implementation.
 */

#ifndef _USB_PORT_H_
#define _USB_PORT_H_

#include "rtos_port.h"
#include "aic_co_list.h"
#include "aic_usb_types.h"
#include "usb_def.h"

#define CONFIG_RXTASK_INUSB    0
#define CONFIG_RX_POLLING      0
#define CONFIG_IRQ_SUS         0

/* USB TX endpoint selection (mirrors the SDIO FUNC_1/FUNC_2 split) */
#define USB_EP_DATA            0    /* Data endpoint (bulk OUT data) */
#define USB_EP_MSG             1    /* Message endpoint (bulk OUT msg, optional) */

/* Export variables (provided by platform or stubs)
 * Global device instance is named g_aic_usb_dev: some platform USB host stacks
 * already `typedef u8 usb_dev`, which would clash (see aic_bus.h aic_bus_dev) */
extern int  msgcfm_poll_en;
extern uint8_t usb_unexcept_test;
extern struct aic_usb_dev g_aic_usb_dev;

/* ================================================================ */
/*  CO → Port downlink API (called by CO, implemented by Port)      */
/*  SDIO equivalent: aicwf_sdio_writesb / aicwf_sdio_readsb         */
/* ================================================================ */

/*
 * USB function init: parse endpoints, allocate the URB pool and create sync
 * primitives. Does not submit RX URBs (aicwf_usb_rx_submit_all does that).
 * Mirrors Linux aicwf_usb_init + aicwf_parse_usb.
 * No registers are configured (USB has no SDIO function registers).
 *
 * @chipid: chip ID (PRODUCT_ID_AIC8801/DC/DW/D80, etc.)
 * @usbdev: USB device structure pointer
 * Return: 0 on success, negative on failure
 */
int  aicwf_usb_func_init(uint16_t chipid, struct aic_usb_dev *usbdev);

/*
 * USB driver registration: register the driver with the platform USB core.
 * Mirrors Linux usb_register(&aicwf_usbdrvr).
 * RTOS platforms may call func_init directly during initialization instead.
 */
int  aicwf_usb_drv_register(void);

/*
 * Submit a TX bulk OUT URB (asynchronous).
 * SDIO equivalent: aicwf_sdio_writesb_msg / aicwf_sdio_writesb.
 * Linux equivalent: usb_submit_urb inside aicwf_usb_bus_txmsg / _txdata.
 *
 * CO calls this after packing the msg header to submit the URB.
 * Port handles URB allocation, fill_bulk_urb and submit_urb.
 * On completion Port calls aicwf_usb_tx_complete to notify CO.
 *
 * @ep: USB_EP_DATA or USB_EP_MSG (selects the bulk OUT endpoint)
 * @buf: transmit buffer (already includes the 4B usb_header)
 * @len: data length in bytes
 * Return: 0 on success (URB submitted), negative on failure
 */
int  aicwf_usb_submit_tx_urb(uint8_t ep, uint8_t *buf, uint32_t len);

/*
 * Single DATA packet send: prepend the 4B USB header (len+type) while copying.
 * Used by the non-AGGR aicwf_usb_send path; payload is hostdesc+frame, no USB header.
 */
int  aicwf_usb_submit_tx_data(uint8_t *payload, uint32_t payload_len);

/*
 * Wait synchronously for a TX message to complete (msg path only).
 * Mirrors wait_event_timeout(msg_wait) inside Linux aicwf_usb_bus_txmsg.
 *
 * CO calls this after aicwf_usb_submit_tx_urb(USB_EP_MSG, ...).
 * Port wakes the waiter from the msg URB complete callback.
 *
 * @timeout_ms: timeout in milliseconds
 * Return: 0 on success (URB done), negative on timeout or failure
 */
int  aicwf_usb_wait_tx_msg_complete(uint32_t timeout_ms);

/*
 * Query the number of free TX URBs (flow-control watermark).
 * Mirrors Linux aicwf_usb_dev.tx_free_count.
 *
 * CO calls this from aicwf_usb_send_check to decide whether to send.
 * When the value drops below LOW_WATER, CO should stop sending.
 *
 * Return: number of free TX URBs
 */
uint32_t aicwf_usb_tx_free_count(void);

/*
 * Submit all RX bulk IN URBs (persistent).
 * Mirrors Linux aicwf_usb_rx_submit_all_urb.
 *
 * CO calls this from aicwf_usb_host_init to start the RX path.
 * Port takes every URB from rx_free_list and calls usb_submit_urb.
 * On completion Port calls aicwf_usb_rx_complete to report the data.
 *
 * Return: 0 on success, negative on failure
 */
int  aicwf_usb_rx_submit_all(void);

/*
 * Call before FW start_app: the chip soft-disconnects and re-enumerates as 8d81/8d83.
 * Then call aicwf_usb_wait_reconnect() to wait for the new device.
 */
void aicwf_usb_expect_reconnect(void);
int  aicwf_usb_wait_reconnect(uint32_t timeout_ms);

/*
 * Cancel all pending TX/RX URBs.
 * Mirrors Linux usb_kill_urb + usb_unlink_urb.
 *
 * CO calls this from aicwf_usb_host_predeinit/deinit to stop transfers.
 */
void aicwf_usb_kill_all_tx_urb(void);
void aicwf_usb_kill_all_rx_urb(void);

/* ================================================================ */
/*  Port → CO uplink callbacks (implemented by CO, called by Port)  */
/*  SDIO equivalent: SDIO ISR trigger → aicwf_sdio_rx_task         */
/*  USB equivalent: URB complete callback → aicwf_usb_rx_complete  */
/* ================================================================ */

/*
 * RX URB completion callback (called by Port).
 * Mirrors Linux aicwf_usb_rx_complete.
 *
 * Port calls this when a bulk IN URB completes and reports the data to CO.
 * CO parses the 4B header, unpacks, enqueues to rxq and wakes rx_task.
 *
 * @buf: receive buffer (URB transfer_buffer)
 * @actual_len: URB actual_length (bytes actually received)
 */
void aicwf_usb_rx_complete(uint8_t *buf, uint32_t actual_len);

/*
 * TX URB completion callback (called by Port).
 * Mirrors waking msg_wait inside the Linux TX URB complete callback.
 *
 * Port calls this when a bulk OUT URB completes to notify CO.
 * CO (or Port) returns the URB to tx_free_list and wakes the msg waiter.
 *
 * @ep: USB_EP_DATA or USB_EP_MSG
 * @status: URB completion status (0 success, negative failure)
 */
void aicwf_usb_tx_complete(uint8_t ep, int status);

#endif /* _USB_PORT_H_ */
