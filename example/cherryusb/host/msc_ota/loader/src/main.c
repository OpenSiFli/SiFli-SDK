/*
 * SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdio.h>
#include <string.h>
#include <rtthread.h>
#include <dfs_fs.h>
#include <board.h>
#include "usbh_core.h"
#include "usbh_msc.h"
#include "udisk_ota_common.h"

#define LOG_TAG "msc_ota.loader"
#include <ulog.h>

#define OTA_IO_BUF_SIZE         (4096U)
#define OTA_MOUNT_MAX           (32U)
#define OTA_PATH_MAX            (128U)

#if defined(CODE_START_ADDR) && defined(CODE_SIZE)
#if ((CODE_START_ADDR) < (HCPU_FLASH_CODE_START_ADDR + HCPU_FLASH_CODE_SIZE)) && \
    ((CODE_START_ADDR + CODE_SIZE) > HCPU_FLASH_CODE_START_ADDR)
    #error "Loader CODE_START_ADDR overlaps HCPU_FLASH_CODE; link into the dfu partition"
#endif
#endif

/* Kept in SRAM so NOR Flash write operations never read from the erased region. */
static ALIGN(4) uint8_t s_io_buf[OTA_IO_BUF_SIZE];
static struct rt_semaphore s_udisk_sem;
static struct rt_mutex s_state_lock;
static struct rt_mutex s_ota_lock;
static bool s_app_erased = false;
static bool s_ota_running = false;
static bool s_ota_cancelled = false;
static char s_dev_name[OTA_MOUNT_MAX] = "";
static char s_mount_point[OTA_MOUNT_MAX] = "/";
static char s_req_file[OTA_PATH_MAX] = UDISK_OTA_DEFAULT_FILE;

/**
 * @brief Default no-op progress/status hook.
 *
 * Override this function in another source file (e.g. LVGL UI, LED, or status
 * protocol) to display OTA state and progress without modifying loader/src/main.c.
 */
RT_WEAK void udisk_ota_progress_hook(udisk_ota_state_t state,
                                     uint8_t percent,
                                     uint32_t done_bytes,
                                     uint32_t total_bytes,
                                     int err_code)
{
    (void)state;
    (void)percent;
    (void)done_bytes;
    (void)total_bytes;
    (void)err_code;
}

/**
 * @brief CherryUSB DFS mount callback overriding __WEAK mount_udisk_hook in usbh_dfs.c.
 */
void mount_udisk_hook(struct usbh_msc *msc_class, const char *dev_name, const char *mount_point)
{
    (void)msc_class;

    LOG_I("U-disk mounted: dev=%s mount=%s",
          dev_name ? dev_name : "?",
          mount_point ? mount_point : "/");

    rt_mutex_take(&s_state_lock, RT_WAITING_FOREVER);
    if ((dev_name != NULL) && (dev_name[0] != '\0'))
    {
        rt_strncpy(s_dev_name, dev_name, sizeof(s_dev_name) - 1U);
        s_dev_name[sizeof(s_dev_name) - 1U] = '\0';
    }
    if ((mount_point != NULL) && (mount_point[0] != '\0'))
    {
        rt_strncpy(s_mount_point, mount_point, sizeof(s_mount_point) - 1U);
        s_mount_point[sizeof(s_mount_point) - 1U] = '\0';
    }
    rt_mutex_release(&s_state_lock);

    rt_sem_release(&s_udisk_sem);
}

static bool _is_udisk_mounted(const char *dev_name, const char *mount_point)
{
    rt_device_t dev;
    struct dfs_filesystem *fs;

    if ((dev_name == NULL) || (dev_name[0] == '\0') ||
        (mount_point == NULL) || (mount_point[0] == '\0'))
    {
        return false;
    }

    dev = rt_device_find(dev_name);
    if (dev == RT_NULL)
    {
        return false;
    }

    fs = dfs_filesystem_lookup(mount_point);
    return ((fs != RT_NULL) && (fs->dev_id == dev));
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

static bool _validate_vectors(const uint8_t *first_8_bytes, uint32_t img_size)
{
    uint32_t initial_sp = 0;
    uint32_t reset_vec = 0;

    memcpy(&initial_sp, first_8_bytes, sizeof(initial_sp));
    memcpy(&reset_vec, first_8_bytes + 4, sizeof(reset_vec));

    if (!udisk_ota_validate_vectors(first_8_bytes, img_size))
    {
        LOG_E("Invalid Cortex-M vectors: SP=0x%08x Reset=0x%08x (payload=0x%08x..0x%08x)",
              initial_sp, reset_vec,
              (uint32_t)HCPU_FLASH_CODE_START_ADDR,
              (uint32_t)(HCPU_FLASH_CODE_START_ADDR + img_size));
        return false;
    }

    LOG_I("Vector table OK: SP=0x%08x Reset=0x%08x", initial_sp, reset_vec);
    return true;
}

static void _build_pkg_path(const char *mount_point,
                            const char *rel_or_abs,
                            char *out,
                            size_t out_sz)
{
    if ((rel_or_abs == NULL) || (rel_or_abs[0] == '\0'))
    {
        rel_or_abs = UDISK_OTA_DEFAULT_FILE;
    }

    if (strcmp(mount_point, "/") == 0)
    {
        if (rel_or_abs[0] == '/')
        {
            rt_snprintf(out, out_sz, "%s", rel_or_abs);
        }
        else
        {
            rt_snprintf(out, out_sz, "/%s", rel_or_abs);
        }
    }
    else
    {
        const char *name = (rel_or_abs[0] == '/') ? (rel_or_abs + 1) : rel_or_abs;
        rt_snprintf(out, out_sz, "%s/%s", mount_point, name);
    }
}

/**
 * @brief Phase 1: Validate package header, vectors, and full CRC-32 before touching Flash.
 *
 * Reports overall progress in the range 0..10% via udisk_ota_progress_hook().
 */
static int _preverify_package(FILE *fp, udisk_ota_pkg_hdr_t *out_hdr)
{
    CRC_HandleTypeDef hcrc;
    long file_len;
    uint32_t remaining;
    uint32_t calc_crc = 0;
    uint8_t last_pct = 0;
    bool checked_vec = false;

    if (fseek(fp, 0, SEEK_END) != 0)
    {
        LOG_E("fseek(SEEK_END) failed");
        udisk_ota_progress_hook(UDISK_OTA_STATE_ERROR, 0U, 0U, 0U, -RT_EIO);
        return -RT_EIO;
    }

    file_len = ftell(fp);
    if (file_len < (long)(sizeof(udisk_ota_pkg_hdr_t) + 64U))
    {
        LOG_E("Package file too small: %ld bytes", file_len);
        udisk_ota_progress_hook(UDISK_OTA_STATE_ERROR, 0U, 0U, 0U, -RT_EINVAL);
        return -RT_EINVAL;
    }

    if (fseek(fp, 0, SEEK_SET) != 0)
    {
        LOG_E("fseek(SEEK_SET) failed");
        udisk_ota_progress_hook(UDISK_OTA_STATE_ERROR, 0U, 0U, 0U, -RT_EIO);
        return -RT_EIO;
    }

    if (_read_exact(fp, (uint8_t *)out_hdr, sizeof(*out_hdr)) != RT_EOK)
    {
        LOG_E("Failed to read package header");
        udisk_ota_progress_hook(UDISK_OTA_STATE_ERROR, 0U, 0U, 0U, -RT_EIO);
        return -RT_EIO;
    }

    if (!udisk_ota_validate_hdr(out_hdr, HCPU_FLASH_CODE_START_ADDR, HCPU_FLASH_CODE_SIZE))
    {
        LOG_E("Invalid package header: magic=0x%08x ver=%u size=%u target=0x%08x",
              out_hdr->magic, out_hdr->hdr_version, out_hdr->img_size, out_hdr->target_addr);
        udisk_ota_progress_hook(UDISK_OTA_STATE_ERROR, 0U, 0U, 0U, -RT_EINVAL);
        return -RT_EINVAL;
    }

    if ((uint32_t)file_len != (out_hdr->hdr_size + out_hdr->img_size))
    {
        LOG_E("File length mismatch: file=%ld expected=%u (hdr=%u + img=%u)",
              file_len, out_hdr->hdr_size + out_hdr->img_size,
              out_hdr->hdr_size, out_hdr->img_size);
        udisk_ota_progress_hook(UDISK_OTA_STATE_ERROR, 0U, 0U, out_hdr->img_size, -RT_EINVAL);
        return -RT_EINVAL;
    }

    out_hdr->fw_version[UDISK_OTA_PKG_VERSION_MAX - 1U] = '\0';
    LOG_I("Header OK: fw_ver='%s' img_size=%u img_crc=0x%08x",
          out_hdr->fw_version[0] ? out_hdr->fw_version : "(empty)",
          out_hdr->img_size, out_hdr->img_crc32);

    if (udisk_ota_crc32_begin(&hcrc) != HAL_OK)
    {
        LOG_E("HAL_CRC init failed");
        udisk_ota_progress_hook(UDISK_OTA_STATE_ERROR, 0U, 0U, out_hdr->img_size, -RT_ERROR);
        return -RT_ERROR;
    }

    udisk_ota_progress_hook(UDISK_OTA_STATE_PREVERIFY, 0U, 0U, out_hdr->img_size, RT_EOK);

    remaining = out_hdr->img_size;
    while (remaining > 0U)
    {
        uint32_t chunk = udisk_ota_safe_chunk_len(remaining, OTA_IO_BUF_SIZE);
        uint32_t done;
        uint8_t pct;

        if (_read_exact(fp, s_io_buf, chunk) != RT_EOK)
        {
            LOG_E("U-disk read error during pre-verify (remaining=%u)", remaining);
            udisk_ota_progress_hook(UDISK_OTA_STATE_ERROR, last_pct,
                                    out_hdr->img_size - remaining, out_hdr->img_size, -RT_EIO);
            return -RT_EIO;
        }

        if (!checked_vec)
        {
            if (!_validate_vectors(s_io_buf, out_hdr->img_size))
            {
                udisk_ota_progress_hook(UDISK_OTA_STATE_ERROR, last_pct,
                                        0U, out_hdr->img_size, -RT_EINVAL);
                return -RT_EINVAL;
            }
            checked_vec = true;
        }

        calc_crc = udisk_ota_crc32_update(&hcrc, s_io_buf, chunk);
        remaining -= chunk;

        done = out_hdr->img_size - remaining;
        pct = (uint8_t)(((uint64_t)done * 10U) / out_hdr->img_size);
        if (pct != last_pct)
        {
            udisk_ota_progress_hook(UDISK_OTA_STATE_PREVERIFY, pct,
                                    done, out_hdr->img_size, RT_EOK);
            last_pct = pct;
        }
    }

    if (calc_crc != out_hdr->img_crc32)
    {
        LOG_E("Pre-verify CRC32 mismatch: calc=0x%08x expect=0x%08x (flash not touched)",
              calc_crc, out_hdr->img_crc32);
        udisk_ota_progress_hook(UDISK_OTA_STATE_ERROR, last_pct,
                                out_hdr->img_size, out_hdr->img_size, -RT_ERROR);
        return -RT_ERROR;
    }

    LOG_I("Pre-verify PASSED (CRC32=0x%08x)", calc_crc);
    return RT_EOK;
}

/**
 * @brief Phase 2: Directly overwrite HCPU_FLASH_CODE sector by sector from U-disk.
 *
 * Reports overall progress in the range 10..90% via udisk_ota_progress_hook().
 */
static int _flash_overwrite(FILE *fp, const udisk_ota_pkg_hdr_t *hdr)
{
    uint32_t erase_align;
    uint32_t step;
    uint32_t offset = 0;
    uint32_t last_log_pct = 101U;
    uint8_t last_hook_pct = 10U;
    uintptr_t self_addr = (uintptr_t)&_flash_overwrite;

    if ((self_addr >= (uintptr_t)HCPU_FLASH_CODE_START_ADDR) &&
        (self_addr < (uintptr_t)(HCPU_FLASH_CODE_START_ADDR + HCPU_FLASH_CODE_SIZE)))
    {
        LOG_E("Refusing to flash: loader executes inside HCPU_FLASH_CODE (0x%08x)",
              (uint32_t)self_addr);
        udisk_ota_progress_hook(UDISK_OTA_STATE_ERROR, last_hook_pct, 0U, hdr->img_size, -RT_ERROR);
        return -RT_ERROR;
    }

    erase_align = udisk_ota_flash_erase_size(HCPU_FLASH_CODE_START_ADDR);
    if ((erase_align == 0U) || (erase_align > OTA_IO_BUF_SIZE))
    {
        LOG_E("Unsupported flash erase alignment %u (max buffer %u)", erase_align, OTA_IO_BUF_SIZE);
        udisk_ota_progress_hook(UDISK_OTA_STATE_ERROR, last_hook_pct, 0U, hdr->img_size, -RT_EINVAL);
        return -RT_EINVAL;
    }

    if ((HCPU_FLASH_CODE_START_ADDR % erase_align) != 0U)
    {
        LOG_E("HCPU_FLASH_CODE start 0x%08x is not aligned to erase unit %u",
              (uint32_t)HCPU_FLASH_CODE_START_ADDR, erase_align);
        udisk_ota_progress_hook(UDISK_OTA_STATE_ERROR, last_hook_pct, 0U, hdr->img_size, -RT_EINVAL);
        return -RT_EINVAL;
    }

    step = (OTA_IO_BUF_SIZE / erase_align) * erase_align;

    if (((hdr->img_size + erase_align - 1U) / erase_align) > (HCPU_FLASH_CODE_SIZE / erase_align))
    {
        LOG_E("Aligned image size exceeds HCPU_FLASH_CODE (img=%u, erase_unit=%u, region=0x%x)",
              hdr->img_size, erase_align, (uint32_t)HCPU_FLASH_CODE_SIZE);
        udisk_ota_progress_hook(UDISK_OTA_STATE_ERROR, last_hook_pct, 0U, hdr->img_size, -RT_EINVAL);
        return -RT_EINVAL;
    }

    if (fseek(fp, (long)hdr->hdr_size, SEEK_SET) != 0)
    {
        LOG_E("fseek(payload) failed");
        udisk_ota_progress_hook(UDISK_OTA_STATE_ERROR, last_hook_pct, 0U, hdr->img_size, -RT_EIO);
        return -RT_EIO;
    }

    /* Persist dirty state before touching HCPU_FLASH_CODE so power loss mid-flash is remembered. */
    if (udisk_ota_dirty_mark() != RT_EOK)
    {
        LOG_E("Failed to mark persistent OTA dirty flag (flash not touched)");
        udisk_ota_progress_hook(UDISK_OTA_STATE_ERROR, last_hook_pct, 0U, hdr->img_size, -RT_EIO);
        return -RT_EIO;
    }

    rt_mutex_take(&s_state_lock, RT_WAITING_FOREVER);
    s_app_erased = true;
    rt_mutex_release(&s_state_lock);

    LOG_I("Flashing %u bytes -> 0x%08x (erase_unit=%u)...",
          hdr->img_size, (uint32_t)HCPU_FLASH_CODE_START_ADDR, erase_align);
    udisk_ota_progress_hook(UDISK_OTA_STATE_FLASHING, 10U, 0U, hdr->img_size, RT_EOK);

    while (offset < hdr->img_size)
    {
        uint32_t remaining = hdr->img_size - offset;
        uint32_t chunk = (remaining > step) ? step : remaining;
        uint32_t erase_len = ((chunk + erase_align - 1U) / erase_align) * erase_align;
        uint32_t dst_addr = HCPU_FLASH_CODE_START_ADDR + offset;
        uint32_t log_pct;
        uint8_t hook_pct;

        if ((offset + erase_len) > HCPU_FLASH_CODE_SIZE)
        {
            LOG_E("Erase range overflows HCPU_FLASH_CODE (0x%08x + 0x%x)", dst_addr, erase_len);
            udisk_ota_progress_hook(UDISK_OTA_STATE_ERROR, last_hook_pct,
                                    offset, hdr->img_size, -RT_EINVAL);
            return -RT_EINVAL;
        }

        if (_read_exact(fp, s_io_buf, chunk) != RT_EOK)
        {
            LOG_E("U-disk read failed at offset 0x%x", offset);
            udisk_ota_progress_hook(UDISK_OTA_STATE_ERROR, last_hook_pct,
                                    offset, hdr->img_size, -RT_EIO);
            return -RT_EIO;
        }

        if (rt_flash_erase(dst_addr, (int)erase_len) != RT_EOK)
        {
            LOG_E("Flash erase failed at 0x%08x (len=%u)", dst_addr, erase_len);
            udisk_ota_progress_hook(UDISK_OTA_STATE_ERROR, last_hook_pct,
                                    offset, hdr->img_size, -RT_EIO);
            return -RT_EIO;
        }

        if (rt_flash_write(dst_addr, s_io_buf, (int)chunk) != (int)chunk)
        {
            LOG_E("Flash write failed at 0x%08x (len=%u)", dst_addr, chunk);
            udisk_ota_progress_hook(UDISK_OTA_STATE_ERROR, last_hook_pct,
                                    offset, hdr->img_size, -RT_EIO);
            return -RT_EIO;
        }

        offset += chunk;

        hook_pct = (uint8_t)(10U + (((uint64_t)offset * 80U) / hdr->img_size));
        if (hook_pct != last_hook_pct)
        {
            udisk_ota_progress_hook(UDISK_OTA_STATE_FLASHING, hook_pct,
                                    offset, hdr->img_size, RT_EOK);
            last_hook_pct = hook_pct;
        }

        log_pct = (uint32_t)(((uint64_t)offset * 100U) / hdr->img_size);
        if ((log_pct == 100U) || (last_log_pct == 101U) || ((log_pct / 10U) != (last_log_pct / 10U)))
        {
            LOG_I("Progress: %u%% (%u / %u bytes)", log_pct, offset, hdr->img_size);
            last_log_pct = log_pct;
        }
    }

    return RT_EOK;
}

/**
 * @brief Phase 3: Read back programmed NOR Flash and verify full CRC-32.
 *
 * Reports overall progress in the range 90..99% via udisk_ota_progress_hook().
 */
static int _verify_flashed_image(const udisk_ota_pkg_hdr_t *hdr)
{
    CRC_HandleTypeDef hcrc;
    uint32_t offset = 0;
    uint32_t calc_crc = 0;
    uint8_t last_pct = 90U;

    if (udisk_ota_crc32_begin(&hcrc) != HAL_OK)
    {
        LOG_E("HAL_CRC init failed during read-back verify");
        udisk_ota_progress_hook(UDISK_OTA_STATE_ERROR, last_pct, 0U, hdr->img_size, -RT_ERROR);
        return -RT_ERROR;
    }

    udisk_ota_progress_hook(UDISK_OTA_STATE_VERIFY_FLASH, 90U, 0U, hdr->img_size, RT_EOK);

    while (offset < hdr->img_size)
    {
        uint32_t remaining = hdr->img_size - offset;
        uint32_t chunk = udisk_ota_safe_chunk_len(remaining, OTA_IO_BUF_SIZE);
        uint8_t pct;

        if (rt_flash_read(HCPU_FLASH_CODE_START_ADDR + offset, s_io_buf, (int)chunk) != (int)chunk)
        {
            LOG_E("Flash read-back failed at offset 0x%x", offset);
            udisk_ota_progress_hook(UDISK_OTA_STATE_ERROR, last_pct,
                                    offset, hdr->img_size, -RT_EIO);
            return -RT_EIO;
        }

        calc_crc = udisk_ota_crc32_update(&hcrc, s_io_buf, chunk);
        offset += chunk;

        pct = (uint8_t)(90U + (((uint64_t)offset * 9U) / hdr->img_size));
        if (pct != last_pct)
        {
            udisk_ota_progress_hook(UDISK_OTA_STATE_VERIFY_FLASH, pct,
                                    offset, hdr->img_size, RT_EOK);
            last_pct = pct;
        }
    }

    if (calc_crc != hdr->img_crc32)
    {
        LOG_E("Flash read-back CRC32 mismatch: calc=0x%08x expect=0x%08x",
              calc_crc, hdr->img_crc32);
        udisk_ota_progress_hook(UDISK_OTA_STATE_ERROR, last_pct,
                                hdr->img_size, hdr->img_size, -RT_ERROR);
        return -RT_ERROR;
    }

    LOG_I("Flash read-back verify PASSED (CRC32=0x%08x)", calc_crc);
    return RT_EOK;
}

/**
 * @brief Execute the complete U-disk OTA pipeline and reboot on success.
 */
static int _run_ota(const char *mount_point, const char *req_file)
{
    char full_path[OTA_PATH_MAX];
    udisk_ota_pkg_hdr_t hdr;
    FILE *fp;
    int ret;

    _build_pkg_path(mount_point, req_file, full_path, sizeof(full_path));
    LOG_I("Opening upgrade package: %s", full_path);

    fp = fopen(full_path, "rb");
    if (fp == NULL)
    {
        LOG_W("Upgrade package '%s' not found on U-disk.", full_path);
        udisk_ota_progress_hook(UDISK_OTA_STATE_ERROR, 0U, 0U, 0U, -RT_ERROR);
        return -RT_ERROR;
    }

    ret = _preverify_package(fp, &hdr);
    if (ret != RT_EOK)
    {
        fclose(fp);
        return ret;
    }

    ret = _flash_overwrite(fp, &hdr);
    fclose(fp);
    if (ret != RT_EOK)
    {
        LOG_E("Flash overwrite failed (%d). Bootloader flag kept set for retry.", ret);
        return ret;
    }

    ret = _verify_flashed_image(&hdr);
    if (ret != RT_EOK)
    {
        LOG_E("Read-back verify failed (%d). Bootloader flag kept set for retry.", ret);
        return ret;
    }

    /* Clear bootloader trigger flag ONLY after read-back verification succeeds. */
    ret = udisk_ota_flag_clear();
    if (ret != RT_EOK)
    {
        LOG_E("Failed to clear OTA trigger flag (%d)", ret);
        udisk_ota_progress_hook(UDISK_OTA_STATE_ERROR, 99U, hdr.img_size, hdr.img_size, ret);
        return ret;
    }

    LOG_I("Upgrade succeeded (fw_ver='%s'). Rebooting to user application...",
          hdr.fw_version[0] ? hdr.fw_version : "(empty)");
    udisk_ota_progress_hook(UDISK_OTA_STATE_DONE, 100U, hdr.img_size, hdr.img_size, RT_EOK);
    rt_thread_mdelay(500);
    drv_reboot();
    return RT_EOK;
}

int main(void)
{
    char mount_copy[OTA_MOUNT_MAX];
    char req_copy[OTA_PATH_MAX];

    LOG_I("====================================================");
    LOG_I("  USB MSC OTA Example - Direct-Overwrite Loader");
    LOG_I("====================================================");
    LOG_I("Target HCPU_FLASH_CODE : 0x%08x (size=0x%08x)",
          (uint32_t)HCPU_FLASH_CODE_START_ADDR, (uint32_t)HCPU_FLASH_CODE_SIZE);
    LOG_I("Loader DFU_FLASH_CODE  : 0x%08x (size=0x%08x)",
          (uint32_t)DFU_FLASH_CODE_START_ADDR, (uint32_t)DFU_FLASH_CODE_SIZE);
    LOG_I("Boot trigger flag addr : 0x%08x (set=%d)",
          (uint32_t)UDISK_OTA_FLAG_ADDR, udisk_ota_flag_is_set() ? 1 : 0);

    rt_sem_init(&s_udisk_sem, "udisk_ota", 0, RT_IPC_FLAG_FIFO);
    rt_mutex_init(&s_state_lock, "ota_st", RT_IPC_FLAG_PRIO);
    rt_mutex_init(&s_ota_lock, "ota_run", RT_IPC_FLAG_PRIO);

    udisk_ota_usb_pin_init();
    usbh_initialize(0, (uintptr_t)USBC_BASE, RT_NULL);
    udisk_ota_progress_hook(UDISK_OTA_STATE_WAIT_UDISK, 0U, 0U, 0U, RT_EOK);
    LOG_I("USB Host MSC initialized. Waiting for U-disk with '%s'...", UDISK_OTA_DEFAULT_FILE);

    while (1)
    {
        if (rt_sem_take(&s_udisk_sem, RT_WAITING_FOREVER) == RT_EOK)
        {
            bool cancelled;

            rt_thread_mdelay(100);

            rt_mutex_take(&s_ota_lock, RT_WAITING_FOREVER);

            rt_mutex_take(&s_state_lock, RT_WAITING_FOREVER);
            cancelled = s_ota_cancelled;
            if (!cancelled)
            {
                s_ota_running = true;
                rt_strncpy(mount_copy, s_mount_point, sizeof(mount_copy) - 1U);
                mount_copy[sizeof(mount_copy) - 1U] = '\0';
                rt_strncpy(req_copy, s_req_file, sizeof(req_copy) - 1U);
                req_copy[sizeof(req_copy) - 1U] = '\0';
            }
            rt_mutex_release(&s_state_lock);

            if (!cancelled)
            {
                if (_run_ota(mount_copy, req_copy) != RT_EOK)
                {
                    LOG_W("Waiting for U-disk re-insert or MSH command 'udisk_ota_retry'...");
                }

                rt_mutex_take(&s_state_lock, RT_WAITING_FOREVER);
                s_ota_running = false;
                rt_mutex_release(&s_state_lock);
            }

            rt_mutex_release(&s_ota_lock);
        }
    }

    return 0;
}

#ifdef RT_USING_FINSH
#include <finsh.h>

static void _udisk_ota_info_cmd(int argc, char **argv)
{
    char dev_copy[OTA_MOUNT_MAX];
    char mount_copy[OTA_MOUNT_MAX];
    bool mounted;
    bool erased;
    bool running;
    bool dirty;
    bool vec_ok;

    (void)argc;
    (void)argv;

    rt_mutex_take(&s_state_lock, RT_WAITING_FOREVER);
    rt_strncpy(dev_copy, s_dev_name, sizeof(dev_copy) - 1U);
    dev_copy[sizeof(dev_copy) - 1U] = '\0';
    rt_strncpy(mount_copy, s_mount_point, sizeof(mount_copy) - 1U);
    mount_copy[sizeof(mount_copy) - 1U] = '\0';
    erased = s_app_erased;
    running = s_ota_running;
    rt_mutex_release(&s_state_lock);

    mounted = _is_udisk_mounted(dev_copy, mount_copy);
    dirty = udisk_ota_dirty_is_set();
    vec_ok = udisk_ota_app_vectors_valid();

    rt_kprintf("=== USB MSC OTA Loader Info ===\n");
    rt_kprintf("HCPU_FLASH_CODE : 0x%08x, size=0x%08x\n",
               (uint32_t)HCPU_FLASH_CODE_START_ADDR, (uint32_t)HCPU_FLASH_CODE_SIZE);
    rt_kprintf("DFU_FLASH_CODE  : 0x%08x, size=0x%08x\n",
               (uint32_t)DFU_FLASH_CODE_START_ADDR, (uint32_t)DFU_FLASH_CODE_SIZE);
    rt_kprintf("Flag addr       : 0x%08x, pending=%d\n",
               (uint32_t)UDISK_OTA_FLAG_ADDR, udisk_ota_flag_is_set() ? 1 : 0);
    rt_kprintf("U-disk mounted  : %s (dev='%s', mount='%s')\n",
               mounted ? "yes" : "no",
               mounted ? dev_copy : "-",
               mounted ? mount_copy : "-");
    rt_kprintf("OTA running     : %s\n", running ? "yes" : "no");
    rt_kprintf("App status      : erased=%d dirty=%d vectors_ok=%d\n",
               erased ? 1 : 0, dirty ? 1 : 0, vec_ok ? 1 : 0);
}
MSH_CMD_EXPORT_ALIAS(_udisk_ota_info_cmd, udisk_ota_info, Show USB MSC OTA loader status);

static void _udisk_ota_retry_cmd(int argc, char **argv)
{
    const char *path = ((argc >= 2) && (argv[1][0] != '\0')) ? argv[1] : UDISK_OTA_DEFAULT_FILE;

    rt_mutex_take(&s_state_lock, RT_WAITING_FOREVER);
    rt_strncpy(s_req_file, path, sizeof(s_req_file) - 1U);
    s_req_file[sizeof(s_req_file) - 1U] = '\0';
    rt_mutex_release(&s_state_lock);

    rt_sem_release(&s_udisk_sem);
}
MSH_CMD_EXPORT_ALIAS(_udisk_ota_retry_cmd, udisk_ota_retry, Retry upgrade from U-disk: udisk_ota_retry [path]);

static void _udisk_ota_cancel_cmd(int argc, char **argv)
{
    bool force = ((argc >= 2) && (strcmp(argv[1], "--force") == 0));
    bool erased;
    bool dirty;
    bool vec_ok;

    /* Serialize with _run_ota() so cancel cannot race with an active flash overwrite. */
    if (rt_mutex_take(&s_ota_lock, RT_WAITING_NO) != RT_EOK)
    {
        rt_kprintf("Refusing to exit: OTA upgrade is currently in progress.\n");
        return;
    }

    rt_mutex_take(&s_state_lock, RT_WAITING_FOREVER);
    erased = s_app_erased;
    rt_mutex_release(&s_state_lock);

    dirty = udisk_ota_dirty_is_set();
    vec_ok = udisk_ota_app_vectors_valid();

    if ((erased || dirty || !vec_ok) && !force)
    {
        rt_mutex_release(&s_ota_lock);
        rt_kprintf("Refusing to exit: HCPU_FLASH_CODE may be incomplete "
                   "(erased=%d, dirty=%d, vectors_ok=%d). Retry upgrade or pass --force.\n",
                   erased ? 1 : 0, dirty ? 1 : 0, vec_ok ? 1 : 0);
        return;
    }

    rt_mutex_take(&s_state_lock, RT_WAITING_FOREVER);
    s_ota_cancelled = true;
    rt_mutex_release(&s_state_lock);

    if (udisk_ota_flag_clear() != RT_EOK)
    {
        rt_mutex_take(&s_state_lock, RT_WAITING_FOREVER);
        s_ota_cancelled = false;
        rt_mutex_release(&s_state_lock);
        rt_mutex_release(&s_ota_lock);
        rt_kprintf("Failed to clear bootloader trigger flag.\n");
        return;
    }

    rt_kprintf("Bootloader trigger flag cleared. Rebooting back to user application...\n");
    rt_thread_mdelay(300);
    drv_reboot();
    rt_mutex_release(&s_ota_lock);
}
MSH_CMD_EXPORT_ALIAS(_udisk_ota_cancel_cmd, udisk_ota_cancel, Clear OTA flag and reboot to user application);

#endif /* RT_USING_FINSH */
