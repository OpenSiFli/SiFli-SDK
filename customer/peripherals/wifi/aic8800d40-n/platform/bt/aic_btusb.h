/*
 * SPDX-FileCopyrightText: 2025 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef AIC_BTUSB_H
#define AIC_BTUSB_H

#include <stdint.h>

struct usb_interface;

int aic_btusb_drv_register(void);
void aic_btusb_drv_unregister(void);

/* Called when the WiFi USB probe encounters the BT interface (this platform's USB core only tries the first matching driver) */
int aic_btusb_try_bind(struct usb_interface *intf);

int aic_btusb_ready(void);

int aic_bt_hci_cmd(const uint8_t *cmd, uint16_t cmd_len,
                   uint8_t *rsp, uint16_t rsp_max, uint16_t *rsp_len,
                   uint32_t timeout_ms);

int aic_ble_adv_start(const char *name);
int aic_ble_adv_stop(void);

/* Local RW test characteristic 0xFFF1 (handle 0x0006) */
int aic_ble_test_get(char *buf, int buflen);
int aic_ble_test_set(const char *data, int len);

#endif
