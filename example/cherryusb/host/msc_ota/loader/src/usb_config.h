/*
 * Copyright (c) 2024, sakumisu
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef CHERRYUSB_CONFIG_H
#define CHERRYUSB_CONFIG_H

/* ================ USB Common Configuration ================ */

#include <rtthread.h>

#define CONFIG_USB_PRINTF(...) rt_kprintf(__VA_ARGS__)

#ifndef CONFIG_USB_DBG_LEVEL
    #define CONFIG_USB_DBG_LEVEL USB_DBG_INFO
#endif

#define CONFIG_USB_PRINTF_COLOR_ENABLE

#ifdef CONFIG_USB_DCACHE_ENABLE
    #define CONFIG_USB_ALIGN_SIZE 32
#else
    #define CONFIG_USB_ALIGN_SIZE 4
#endif

#define USB_NOCACHE_RAM_SECTION __attribute__((section(".noncacheable")))

/* ================ USB Host Stack Configuration ================ */

#define CONFIG_USBHOST_MAX_RHPORTS          1
#define CONFIG_USBHOST_MAX_EXTHUBS          0
#define CONFIG_USBHOST_MAX_EHPORTS          4
#define CONFIG_USBHOST_MAX_INTERFACES       8
#define CONFIG_USBHOST_MAX_INTF_ALTSETTINGS 2
#define CONFIG_USBHOST_MAX_ENDPOINTS        4

#define CONFIG_USBHOST_MAX_CDC_ACM_CLASS    1
#define CONFIG_USBHOST_MAX_HID_CLASS        1
#define CONFIG_USBHOST_MAX_MSC_CLASS        2
#define CONFIG_USBHOST_MAX_AUDIO_CLASS      1
#define CONFIG_USBHOST_MAX_VIDEO_CLASS      1

#define CONFIG_USBHOST_DEV_NAMELEN          16

#ifndef CONFIG_USBHOST_PSC_PRIO
    #define CONFIG_USBHOST_PSC_PRIO 4
#endif
#ifndef CONFIG_USBHOST_PSC_STACKSIZE
    #define CONFIG_USBHOST_PSC_STACKSIZE 2048
#endif

#ifndef CONFIG_USBHOST_REQUEST_BUFFER_LEN
    #define CONFIG_USBHOST_REQUEST_BUFFER_LEN 1024
#endif

#ifndef CONFIG_USBHOST_CONTROL_TRANSFER_TIMEOUT
    #define CONFIG_USBHOST_CONTROL_TRANSFER_TIMEOUT 2000
#endif

#ifndef CONFIG_USBHOST_MSC_TIMEOUT
    #define CONFIG_USBHOST_MSC_TIMEOUT 5000
#endif

/* ================ USB Host Port Configuration ================ */

#ifndef CONFIG_USBHOST_MAX_BUS
    #define CONFIG_USBHOST_MAX_BUS 1
#endif

#define CONFIG_USB_MUSB_PIPE_NUM 8
#define CONFIG_USB_MUSB_WITHOUT_MULTIPOINT
#define CONFIG_USB_MUSB_SIFLI

#ifndef usb_phyaddr2ramaddr
    #define usb_phyaddr2ramaddr(addr) (addr)
#endif

#ifndef usb_ramaddr2phyaddr
    #define usb_ramaddr2phyaddr(addr) (addr)
#endif

#ifdef SOC_SF32LB58X
    #define CONFIG_USB_HS
#endif

#endif /* CHERRYUSB_CONFIG_H */
