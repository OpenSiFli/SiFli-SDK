/*
 * SPDX-FileCopyrightText: 2025 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Copyright (C) 2018-2024 AICSemi Ltd.
 *
 * Host-facing HCI: H4 send, RX queue, then upper cb.
 * Transport is compile-time: AIC_HCI_OVER_SDIO (default), AIC_HCI_OVER_UART, or
 * AIC_HCI_OVER_USB (CMake AIC_HCI_TRANSPORT).
 */

#ifndef AIC_HCI_H
#define AIC_HCI_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AIC_HCI_H4_CMD  0x01u
#define AIC_HCI_H4_ACL  0x02u
#define AIC_HCI_H4_SCO  0x03u
#define AIC_HCI_H4_EVT  0x04u

typedef void (*aic_hci_rx_cb_t)(uint8_t type, uint8_t *data, uint16_t len);
/* Whole-frame H4 callback: h4[0] is the type (BLUEDROID vhci path) */
typedef void (*aic_hci_rx_h4_cb_t)(uint8_t *h4, uint16_t len);

int aic_hci_init(void);
/* Symmetric to aic_hci_init: stop the HCI RX task, detach the RX callbacks and release the queue objects (idempotent) */
int aic_hci_deinit(void);
int aic_hci_send(uint8_t type, const uint8_t *data, uint16_t len);
void aic_hci_set_rx_cb(aic_hci_rx_cb_t cb);
/* [BUGFIX] (upstreamed common fix): whole-frame H4 send/receive facade completing the BLUEDROID vhci path
 * (referenced by esp_vhci_port.c; previously undefined in the baseline repo, causing link failures) */
int aic_hci_send_h4(const uint8_t *h4, uint32_t len);
void aic_hci_set_rx_h4_cb(aic_hci_rx_h4_cb_t cb);

#ifdef __cplusplus
}
#endif

#endif /* AIC_HCI_H */
