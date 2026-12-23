/*
 * SPDX-FileCopyrightText: 2019-2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Composite device demo: MTP + CDC ACM, with MTP backed by elm (FatFs) on the
 * the board's Micro SD card.
 *
 * Interface layout:
 *   interface 0 : CDC ACM communication control
 *   interface 1 : CDC ACM data
 *   interface 2 : MTP (Still Image class)
 *
 * Endpoints:
 *   MTP : 0x81 IN, 0x02 OUT, 0x83 INT (same as the standalone MTP example)
 *   CDC : 0x84 INT (notify), 0x05 OUT, 0x86 IN
 */

#include "usbd_core.h"
#include "usbd_mtp.h"
#include "usbd_cdc_acm.h"
#include "usbd_cdc.h"

#include "bf0_hal.h"

#define USBD_VID           0x38f4
#define USBD_PID           0xfffd
/* Keep the Windows MS OS cache separate from the other demo devices. */
#define USBD_BCD_DEVICE    0x0204
#define USBD_MAX_POWER     100

#define MTP_INTERFACE_NUMBER 2

/* MTP endpoints */
#define MTP_IN_EP          0x81
#define MTP_OUT_EP         0x02
#define MTP_INT_EP         0x83

/* CDC ACM endpoints */
#define CDC_INT_EP         0x84
#define CDC_OUT_EP         0x05
#define CDC_IN_EP          0x86

#ifdef CONFIG_USB_HS
    #define CDC_MAX_MPS    USB_BULK_EP_MPS_HS
#else
    #define CDC_MAX_MPS    USB_BULK_EP_MPS_FS
#endif

#if CONFIG_USBDEV_CDC_MAX_BUFSIZE < CDC_MAX_MPS
    #error "CDC buffers must hold at least one bulk packet"
#endif

/* String descriptor indices. 1..3 are fixed by the device descriptor
 * (USB_STRING_MFC_INDEX / USB_STRING_PRODUCT_INDEX / USB_STRING_SERIAL_INDEX),
 * so the per-interface names start after them. */
#define CDC_STRING_INDEX   4
#define MTP_STRING_INDEX   5

#define USB_CONFIG_SIZE (9 + CDC_ACM_DESCRIPTOR_LEN + MTP_DESCRIPTOR_LEN)
#define USB_CONFIG_INTERFACES 3

/* ================= Windows MS OS 2.0 descriptor for MTP ================= */

#define MSOS_VENDOR_CODE        0x01
#define MSOS_CONFIG_HEADER_SIZE 8
#define MSOS_MTP_SUBSET_SIZE    (WINUSB_FUNCTION_SUBSET_HEADER_SIZE + WINUSB_FEATURE_COMPATIBLE_ID_SIZE)
#define MSOS_CONFIG_SUBSET_SIZE (MSOS_CONFIG_HEADER_SIZE + MSOS_MTP_SUBSET_SIZE)
#define MSOS_DESCRIPTOR_SIZE    (WINUSB_DESCRIPTOR_SET_HEADER_SIZE + MSOS_CONFIG_SUBSET_SIZE)

/* MS OS 2.0 serves a fixed descriptor set without an indexed property table. */
__ALIGN_BEGIN static const uint8_t msos_descriptor_set[] __ALIGN_END =
{
    USB_MSOSV2_COMP_ID_SET_HEADER_DESCRIPTOR_INIT(MSOS_DESCRIPTOR_SIZE),

    WBVAL(MSOS_CONFIG_HEADER_SIZE),
    WBVAL(WINUSB_SUBSET_HEADER_CONFIGURATION_TYPE),
    0, 0, /* First configuration (zero-based), reserved. */
    WBVAL(MSOS_CONFIG_SUBSET_SIZE),

    WBVAL(WINUSB_FUNCTION_SUBSET_HEADER_SIZE),
    WBVAL(WINUSB_SUBSET_HEADER_FUNCTION_TYPE),
    MTP_INTERFACE_NUMBER, 0,
    WBVAL(MSOS_MTP_SUBSET_SIZE),

    WBVAL(WINUSB_FEATURE_COMPATIBLE_ID_SIZE),
    WBVAL(WINUSB_FEATURE_COMPATIBLE_ID_TYPE),
    'M', 'T', 'P', 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0,
};

__ALIGN_BEGIN static const uint8_t bos_descriptor[] __ALIGN_END =
{
    USB_BOS_HEADER_DESCRIPTOR_INIT(5 + USB_BOS_CAP_PLATFORM_WINUSB_DESCRIPTOR_LEN, 1),
    USB_BOS_CAP_PLATFORM_WINUSB_DESCRIPTOR_INIT(MSOS_VENDOR_CODE, sizeof(msos_descriptor_set)),
};

static const struct usb_msosv2_descriptor msosv2_desc =
{
    .vendor_code = MSOS_VENDOR_CODE,
    .compat_id = msos_descriptor_set,
    .compat_id_len = sizeof(msos_descriptor_set),
};

static const struct usb_bos_descriptor bos_desc =
{
    .string = bos_descriptor,
    .string_len = sizeof(bos_descriptor),
};

/* ================= Descriptors ================= */

static const uint8_t device_descriptor[] =
{
    /* bDeviceClass/SubClass/Protocol = 0xEF/0x02/0x01: miscellaneous, IAD */
    USB_DEVICE_DESCRIPTOR_INIT(USB_2_1, 0xEF, 0x02, 0x01, USBD_VID, USBD_PID, USBD_BCD_DEVICE, 0x01)
};

static const uint8_t config_descriptor_fs[] =
{
    USB_CONFIG_DESCRIPTOR_INIT(USB_CONFIG_SIZE, USB_CONFIG_INTERFACES, 0x01, USB_CONFIG_BUS_POWERED, USBD_MAX_POWER),
    CDC_ACM_DESCRIPTOR_INIT(0x00, CDC_INT_EP, CDC_OUT_EP, CDC_IN_EP, USB_BULK_EP_MPS_FS, CDC_STRING_INDEX),
    MTP_DESCRIPTOR_INIT(MTP_INTERFACE_NUMBER, MTP_OUT_EP, MTP_IN_EP, MTP_INT_EP, USB_BULK_EP_MPS_FS, MTP_STRING_INDEX),
};

#ifdef CONFIG_USB_HS
static const uint8_t config_descriptor_hs[] =
{
    USB_CONFIG_DESCRIPTOR_INIT(USB_CONFIG_SIZE, USB_CONFIG_INTERFACES, 0x01, USB_CONFIG_BUS_POWERED, USBD_MAX_POWER),
    CDC_ACM_DESCRIPTOR_INIT(0x00, CDC_INT_EP, CDC_OUT_EP, CDC_IN_EP, USB_BULK_EP_MPS_HS, CDC_STRING_INDEX),
    MTP_DESCRIPTOR_INIT(MTP_INTERFACE_NUMBER, MTP_OUT_EP, MTP_IN_EP, MTP_INT_EP, USB_BULK_EP_MPS_HS, MTP_STRING_INDEX),
};

static const uint8_t device_quality_descriptor[] =
{
    USB_DEVICE_QUALIFIER_DESCRIPTOR_INIT(USB_2_1, 0xEF, 0x02, 0x01, 0x01),
};

static const uint8_t other_speed_config_descriptor_hs[] =
{
    USB_OTHER_SPEED_CONFIG_DESCRIPTOR_INIT(USB_CONFIG_SIZE, USB_CONFIG_INTERFACES, 0x01, USB_CONFIG_BUS_POWERED, USBD_MAX_POWER),
    CDC_ACM_DESCRIPTOR_INIT(0x00, CDC_INT_EP, CDC_OUT_EP, CDC_IN_EP, USB_BULK_EP_MPS_FS, CDC_STRING_INDEX),
    MTP_DESCRIPTOR_INIT(MTP_INTERFACE_NUMBER, MTP_OUT_EP, MTP_IN_EP, MTP_INT_EP, USB_BULK_EP_MPS_FS, MTP_STRING_INDEX),
};

static const uint8_t other_speed_config_descriptor_fs[] =
{
    USB_OTHER_SPEED_CONFIG_DESCRIPTOR_INIT(USB_CONFIG_SIZE, USB_CONFIG_INTERFACES, 0x01, USB_CONFIG_BUS_POWERED, USBD_MAX_POWER),
    CDC_ACM_DESCRIPTOR_INIT(0x00, CDC_INT_EP, CDC_OUT_EP, CDC_IN_EP, USB_BULK_EP_MPS_HS, CDC_STRING_INDEX),
    MTP_DESCRIPTOR_INIT(MTP_INTERFACE_NUMBER, MTP_OUT_EP, MTP_IN_EP, MTP_INT_EP, USB_BULK_EP_MPS_HS, MTP_STRING_INDEX),
};
#endif

static const char *string_descriptors[] =
{
    (const char[]){ 0x09, 0x04 },   /* Langid */
    "SiFli",                        /* Manufacturer */
    "SiFli MTP CDC SD DEMO",        /* Product */
    "2026122101",                   /* Serial Number */
    "CDC ACM",                      /* CDC interface */
    "MTP",                          /* MTP interface */
};

static const uint8_t *device_descriptor_callback(uint8_t speed)
{
    (void)speed;

    return device_descriptor;
}

static const uint8_t *config_descriptor_callback(uint8_t speed)
{
#ifdef CONFIG_USB_HS
    if (speed == USB_SPEED_HIGH)
    {
        return config_descriptor_hs;
    }
#else
    (void)speed;
#endif

    return config_descriptor_fs;
}

#ifdef CONFIG_USB_HS
static const uint8_t *device_quality_descriptor_callback(uint8_t speed)
{
    (void)speed;

    return device_quality_descriptor;
}

static const uint8_t *other_speed_config_descriptor_callback(uint8_t speed)
{
    if (speed == USB_SPEED_HIGH)
    {
        return other_speed_config_descriptor_hs;
    }

    return other_speed_config_descriptor_fs;
}
#endif

static const char *string_descriptor_callback(uint8_t speed, uint8_t index)
{
    (void)speed;

    if (index >= (sizeof(string_descriptors) / sizeof(char *)))
    {
        return NULL;
    }
    return string_descriptors[index];
}

const struct usb_descriptor mtp_cdc_descriptor =
{
    .device_descriptor_callback = device_descriptor_callback,
    .config_descriptor_callback = config_descriptor_callback,
#ifdef CONFIG_USB_HS
    .device_quality_descriptor_callback = device_quality_descriptor_callback,
    .other_speed_descriptor_callback = other_speed_config_descriptor_callback,
#endif
    .string_descriptor_callback = string_descriptor_callback,
    .msosv2_descriptor = &msosv2_desc,
    .bos_descriptor = &bos_desc,
};

/* ================= CDC ACM data path ================= */

USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t cdc_read_buffer[CONFIG_USBDEV_CDC_MAX_BUFSIZE];
USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t cdc_write_buffer[CONFIG_USBDEV_CDC_MAX_BUFSIZE];
/* The MUSB port serializes CDC callbacks and device events in its IRQ. */
static bool cdc_tx_busy;
static bool cdc_dtr_enabled;

static void cdc_arm_out(uint8_t busid)
{
    uint16_t mps = usbd_get_ep_mps(busid, CDC_OUT_EP);

    if (mps == 0 || mps > sizeof(cdc_read_buffer) ||
            usbd_ep_start_read(busid, CDC_OUT_EP, cdc_read_buffer, mps) != 0)
    {
        rt_kprintf("CDC: failed to arm OUT endpoint\n");
    }
}

static void usbd_event_handler(uint8_t busid, uint8_t event)
{
    switch (event)
    {
    case USBD_EVENT_RESET:
    case USBD_EVENT_DISCONNECTED:
        cdc_tx_busy = false;
        cdc_dtr_enabled = false;
        break;

    case USBD_EVENT_CONNECTED:
        break;

    case USBD_EVENT_RESUME:
        break;

    case USBD_EVENT_SUSPEND:
        break;

    case USBD_EVENT_CONFIGURED:
        /* Reopening the endpoints can cancel an IN transfer without a callback. */
        cdc_tx_busy = false;
        rt_kprintf("USB configured: MTP + CDC ACM ready\n");
        cdc_arm_out(busid);
        break;

    case USBD_EVENT_SET_REMOTE_WAKEUP:
        break;

    case USBD_EVENT_CLR_REMOTE_WAKEUP:
        break;

    default:
        break;
    }
}

void usbd_cdc_acm_bulk_out(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    (void)ep;

    if (nbytes > 0 && nbytes <= sizeof(cdc_write_buffer) && cdc_dtr_enabled)
    {
        memcpy(cdc_write_buffer, cdc_read_buffer, nbytes);
        if (usbd_ep_start_write(busid, CDC_IN_EP, cdc_write_buffer, nbytes) == 0)
        {
            /* Leave OUT unarmed while IN owns the current echo. */
            cdc_tx_busy = true;
            return;
        }
        rt_kprintf("CDC: failed to send echo\n");
    }

    cdc_arm_out(busid);
}

void usbd_cdc_acm_bulk_in(uint8_t busid, uint8_t ep, uint32_t nbytes)
{
    uint16_t mps = usbd_get_ep_mps(busid, ep);

    if (!cdc_tx_busy)
    {
        return;
    }
    if (nbytes != 0 && mps != 0 && nbytes % mps == 0)
    {
        /* Keep OUT paused until the terminating ZLP completes. */
        if (usbd_ep_start_write(busid, CDC_IN_EP, NULL, 0) == 0)
        {
            return;
        }
        rt_kprintf("CDC: failed to send echo ZLP\n");
    }

    cdc_tx_busy = false;
    cdc_arm_out(busid);
}

void usbd_cdc_acm_set_dtr(uint8_t busid, uint8_t intf, bool dtr)
{
    (void)busid;
    (void)intf;

    cdc_dtr_enabled = dtr;
}

/* ================= Stack initialisation ================= */

static struct usbd_interface intf_cdc_cmd;
static struct usbd_interface intf_cdc_data;
static struct usbd_interface intf_mtp;

static struct usbd_endpoint cdc_out_ep =
{
    .ep_addr = CDC_OUT_EP,
    .ep_cb = usbd_cdc_acm_bulk_out
};

static struct usbd_endpoint cdc_in_ep =
{
    .ep_addr = CDC_IN_EP,
    .ep_cb = usbd_cdc_acm_bulk_in
};

extern int usbd_mtp_mount(void);

void mtp_cdc_init(uint8_t busid, uint32_t reg_base)
{
    /* Start the composite device only after the SD volume is mounted. */
    if (usbd_mtp_mount() != 0)
    {
        return;
    }

    usbd_desc_register(busid, &mtp_cdc_descriptor);

    /* CDC ACM: control interface + data interface */
    usbd_add_interface(busid, usbd_cdc_acm_init_intf(busid, &intf_cdc_cmd));
    usbd_add_interface(busid, usbd_cdc_acm_init_intf(busid, &intf_cdc_data));
    usbd_add_endpoint(busid, &cdc_out_ep);
    usbd_add_endpoint(busid, &cdc_in_ep);

    /* MTP: single interface, 3 endpoints */
    usbd_add_interface(busid, usbd_mtp_init_intf(&intf_mtp, MTP_OUT_EP, MTP_IN_EP, MTP_INT_EP));

    usbd_initialize(busid, reg_base, usbd_event_handler);
}
