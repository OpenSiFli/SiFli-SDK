/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdio.h>
#include <string.h>
#include <rtthread.h>
#include <board.h>
#include "udisk_ota_common.h"

#ifdef EXAMPLE_AUTO_DETECT_UDISK
    #include "usbh_core.h"
    #include "usbh_msc.h"
#endif

#define LOG_TAG "msc_ota.app"
#include <ulog.h>

#ifndef EXAMPLE_APP_VERSION
    #define EXAMPLE_APP_VERSION "1.0.0"
#endif

static struct rt_mutex s_ota_enter_lock;

/**
 * @brief Set the bootloader OTA trigger flag and reboot into the USB OTA loader.
 *
 * @return RT_EOK on success (does not return after reboot), negative error code on failure.
 */
static int _enter_ota_mode(void)
{
    int ret;

    if (rt_mutex_take(&s_ota_enter_lock, RT_WAITING_NO) != RT_EOK)
    {
        LOG_W("OTA mode transition already in progress.");
        return -RT_EBUSY;
    }

    LOG_I("Setting OTA trigger flag at 0x%08x...", (uint32_t)UDISK_OTA_FLAG_ADDR);

    ret = udisk_ota_flag_set();
    if (ret != RT_EOK)
    {
        LOG_E("Failed to write OTA trigger flag (%d)", ret);
        rt_mutex_release(&s_ota_enter_lock);
        return ret;
    }

    LOG_I("Trigger flag set. Rebooting into USB OTA loader...");
    rt_thread_mdelay(300);
    drv_reboot();
    rt_mutex_release(&s_ota_enter_lock);
    return RT_EOK;
}

#ifdef EXAMPLE_AUTO_DETECT_UDISK

#define APP_OTA_IO_BUF_SIZE     (4096U)
#define APP_OTA_MOUNT_MAX       (32U)
#define APP_OTA_MOUNT_QUEUE_LEN (4U)
#define APP_OTA_MOUNT_POOL_SIZE ((APP_OTA_MOUNT_MAX + sizeof(void *)) * APP_OTA_MOUNT_QUEUE_LEN)

static ALIGN(4) uint8_t s_io_buf[APP_OTA_IO_BUF_SIZE];
static struct rt_messagequeue s_mount_mq;
static ALIGN(4) uint8_t s_mount_mq_pool[APP_OTA_MOUNT_POOL_SIZE];

/**
 * @brief CherryUSB DFS mount callback invoked from the usbh_msc thread.
 */
void mount_udisk_hook(struct usbh_msc *msc_class, const char *dev_name, const char *mount_point)
{
    char mount_msg[APP_OTA_MOUNT_MAX];
    const char *mp = ((mount_point != NULL) && (mount_point[0] != '\0')) ? mount_point : "/";

    (void)msc_class;

    LOG_I("U-disk mounted: dev=%s mount=%s",
          dev_name ? dev_name : "?",
          mp);

    memset(mount_msg, 0, sizeof(mount_msg));
    rt_strncpy(mount_msg, mp, sizeof(mount_msg) - 1U);

    if (rt_mq_send(&s_mount_mq, mount_msg, sizeof(mount_msg)) != RT_EOK)
    {
        LOG_W("Mount event queue full; dropping mount='%s'", mount_msg);
    }
}

static int _read_exact(FILE *fp, uint8_t *buf, uint32_t len)
{
    uint32_t total = 0;

    while (total < len)
    {
        size_t n = fread(buf + total, 1, len - total, fp);
        if (n == 0)
        {
            return -RT_EIO;
        }
        total += (uint32_t)n;
    }

    return RT_EOK;
}

static int _verify_pkg_payload(FILE *fp, const udisk_ota_pkg_hdr_t *hdr)
{
    CRC_HandleTypeDef hcrc;
    uint32_t remaining = hdr->img_size;
    uint32_t calc_crc = 0;
    bool checked_vec = false;

    if (udisk_ota_crc32_begin(&hcrc) != HAL_OK)
    {
        LOG_E("HAL_CRC init failed while verifying package");
        return -RT_ERROR;
    }

    while (remaining > 0U)
    {
        uint32_t chunk = udisk_ota_safe_chunk_len(remaining, sizeof(s_io_buf));

        if (_read_exact(fp, s_io_buf, chunk) != RT_EOK)
        {
            LOG_W("U-disk read failed while verifying package (remaining=%u)", remaining);
            return -RT_EIO;
        }

        if (!checked_vec)
        {
            if (!udisk_ota_validate_vectors(s_io_buf, hdr->img_size))
            {
                LOG_W("Package Cortex-M vector check failed; ignoring.");
                return -RT_EINVAL;
            }
            checked_vec = true;
        }

        calc_crc = udisk_ota_crc32_update(&hcrc, s_io_buf, chunk);
        remaining -= chunk;
    }

    if (calc_crc != hdr->img_crc32)
    {
        LOG_W("Package payload CRC32 mismatch (calc=0x%08x expect=0x%08x); ignoring.",
              calc_crc, hdr->img_crc32);
        return -RT_ERROR;
    }

    return RT_EOK;
}

/**
 * @brief Scan mounted U-disk for /update.bin and trigger OTA if checksum differs.
 */
static void _check_udisk_for_upgrade(const char *mount_point)
{
    const char *mp = ((mount_point != NULL) && (mount_point[0] != '\0')) ? mount_point : "/";
    char full_path[128];
    udisk_ota_pkg_hdr_t hdr;
    FILE *fp;
    long file_len;
    uint32_t running_crc = 0;
    int ret;

    if (strcmp(mp, "/") == 0)
    {
        rt_snprintf(full_path, sizeof(full_path), "%s", UDISK_OTA_DEFAULT_FILE);
    }
    else
    {
        const char *name = (UDISK_OTA_DEFAULT_FILE[0] == '/')
                           ? (UDISK_OTA_DEFAULT_FILE + 1)
                           : UDISK_OTA_DEFAULT_FILE;
        rt_snprintf(full_path, sizeof(full_path), "%s/%s", mp, name);
    }

    fp = fopen(full_path, "rb");
    if (fp == NULL)
    {
        LOG_I("No '%s' found on U-disk.", full_path);
        return;
    }

    if (fseek(fp, 0, SEEK_END) != 0)
    {
        fclose(fp);
        LOG_W("Failed to seek '%s'", full_path);
        return;
    }

    file_len = ftell(fp);
    if (file_len < (long)(sizeof(hdr) + 64U))
    {
        fclose(fp);
        LOG_W("'%s' too small (%ld bytes); ignoring.", full_path, file_len);
        return;
    }

    if (fseek(fp, 0, SEEK_SET) != 0)
    {
        fclose(fp);
        return;
    }

    if (_read_exact(fp, (uint8_t *)&hdr, sizeof(hdr)) != RT_EOK)
    {
        fclose(fp);
        LOG_W("'%s' header read failed.", full_path);
        return;
    }

    if (!udisk_ota_validate_hdr(&hdr, HCPU_FLASH_CODE_START_ADDR, HCPU_FLASH_CODE_SIZE))
    {
        fclose(fp);
        LOG_W("'%s' header validation failed; ignoring.", full_path);
        return;
    }

    if ((uint32_t)file_len != (hdr.hdr_size + hdr.img_size))
    {
        fclose(fp);
        LOG_W("'%s' length mismatch (file=%ld expect=%u); ignoring.",
              full_path, file_len, hdr.hdr_size + hdr.img_size);
        return;
    }

    ret = _verify_pkg_payload(fp, &hdr);
    fclose(fp);
    if (ret != RT_EOK)
    {
        return;
    }

    hdr.fw_version[UDISK_OTA_PKG_VERSION_MAX - 1U] = '\0';

    ret = udisk_ota_calc_flash_crc32(HCPU_FLASH_CODE_START_ADDR,
                                     hdr.img_size,
                                     s_io_buf,
                                     sizeof(s_io_buf),
                                     &running_crc);
    if (ret != RT_EOK)
    {
        LOG_E("Failed to calculate running firmware CRC32 (%d)", ret);
        return;
    }

    LOG_I("OTA check: pkg_ver='%s', size=%u, udisk_crc=0x%08x, running_crc=0x%08x",
          hdr.fw_version[0] ? hdr.fw_version : "(empty)",
          hdr.img_size, hdr.img_crc32, running_crc);

    if (running_crc == hdr.img_crc32)
    {
        LOG_I("Firmware checksum matches running firmware (0x%08x). Skipping upgrade.",
              running_crc);
        return;
    }

    LOG_I("Firmware checksum differs (0x%08x != 0x%08x). Entering USB OTA loader...",
          running_crc, hdr.img_crc32);
    _enter_ota_mode();
}

#endif /* EXAMPLE_AUTO_DETECT_UDISK */

int main(void)
{
    LOG_I("====================================================");
    LOG_I("  USB MSC OTA Example - User Application");
    LOG_I("  Firmware Version : %s", EXAMPLE_APP_VERSION);
    LOG_I("  Built            : %s %s", __DATE__, __TIME__);
    LOG_I("====================================================");
    LOG_I("HCPU_FLASH_CODE : 0x%08x (size=0x%08x)",
          (uint32_t)HCPU_FLASH_CODE_START_ADDR, (uint32_t)HCPU_FLASH_CODE_SIZE);
    LOG_I("DFU_FLASH_CODE  : 0x%08x (size=0x%08x)",
          (uint32_t)DFU_FLASH_CODE_START_ADDR, (uint32_t)DFU_FLASH_CODE_SIZE);
    LOG_I("OTA flag addr   : 0x%08x", (uint32_t)UDISK_OTA_FLAG_ADDR);
    LOG_I("Run MSH command 'ota_usb' to enter the USB OTA loader.");

    rt_mutex_init(&s_ota_enter_lock, "ota_ent", RT_IPC_FLAG_PRIO);

#ifdef EXAMPLE_AUTO_DETECT_UDISK
    rt_mq_init(&s_mount_mq, "app_mnt", s_mount_mq_pool, APP_OTA_MOUNT_MAX,
               sizeof(s_mount_mq_pool), RT_IPC_FLAG_FIFO);
    udisk_ota_usb_pin_init();
    usbh_initialize(0, (uintptr_t)USBC_BASE, RT_NULL);
    LOG_I("Auto-detect enabled: plug in a U-disk with '%s' to auto-upgrade.",
          UDISK_OTA_DEFAULT_FILE);

    while (1)
    {
        char mount_copy[APP_OTA_MOUNT_MAX];

        if (rt_mq_recv(&s_mount_mq, mount_copy, sizeof(mount_copy), RT_WAITING_FOREVER) == RT_EOK)
        {
            mount_copy[sizeof(mount_copy) - 1U] = '\0';
            rt_thread_mdelay(100);
            _check_udisk_for_upgrade(mount_copy);
        }
    }
#else
    while (1)
    {
        rt_thread_mdelay(1000);
    }
#endif

    return 0;
}

#ifdef RT_USING_FINSH
#include <finsh.h>

static void _ota_usb_cmd(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    _enter_ota_mode();
}
MSH_CMD_EXPORT_ALIAS(_ota_usb_cmd, ota_usb, Set OTA trigger flag and reboot into USB OTA loader);

static void _app_info_cmd(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    rt_kprintf("App version     : %s\n", EXAMPLE_APP_VERSION);
    rt_kprintf("Built           : %s %s\n", __DATE__, __TIME__);
    rt_kprintf("HCPU_FLASH_CODE : 0x%08x (size=0x%08x)\n",
               (uint32_t)HCPU_FLASH_CODE_START_ADDR, (uint32_t)HCPU_FLASH_CODE_SIZE);
    rt_kprintf("DFU_FLASH_CODE  : 0x%08x (size=0x%08x)\n",
               (uint32_t)DFU_FLASH_CODE_START_ADDR, (uint32_t)DFU_FLASH_CODE_SIZE);
    rt_kprintf("Trigger flag    : addr=0x%08x pending=%d\n",
               (uint32_t)UDISK_OTA_FLAG_ADDR, udisk_ota_flag_is_set() ? 1 : 0);
}
MSH_CMD_EXPORT_ALIAS(_app_info_cmd, app_info, Print user application version and OTA layout);

#endif /* RT_USING_FINSH */
