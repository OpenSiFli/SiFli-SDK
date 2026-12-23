/*
 * SPDX-FileCopyrightText: 2019-2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "usbd_core.h"
#include "usbd_mtp.h"

#include <rtthread.h>
#include <dfs_posix.h>
#include <dfs_fs.h>
#include <fcntl.h>

/* The SDMMC2 host registers its card block device as sd1. */
#define MTP_SD_DEVICE        "sd1"
#define MTP_SD_MOUNT_POINT   "/"
#define MTP_SD_WAIT_ATTEMPTS 30
#define MTP_SD_WAIT_MS       100

static bool sd_mounted;
/* The responder serializes directory scans, closing each before opening another. */
static struct
{
    DIR *dir;
    bool root;
    struct mtp_dirent entry;
} scan;

/* Map MTP paths to DFS paths, excluding the separate /dev mount. */
static bool mtp_sd_path(const char *path, char *out, size_t size)
{
    size_t used = 0;

    if (path == NULL || size < 2)
    {
        return false;
    }
    if (strncmp(path, "0:", 2) == 0)
    {
        path += 2;
    }
    if (*path != '\0' && *path != '/')
    {
        return false;
    }
    while (*path != '\0')
    {
        const char *start;
        size_t len;

        while (*path == '/')
        {
            path++;
        }
        start = path;
        while (*path != '\0' && *path != '/')
        {
            if (*path == ':' || *path == '\\')
            {
                return false;
            }
            path++;
        }
        len = (size_t)(path - start);
        if (len == 0)
        {
            break;
        }
        if ((len == 1 && start[0] == '.') ||
                (len == 2 && start[0] == '.' && start[1] == '.') ||
                (used == 0 && len == 3 &&
                 (start[0] == 'd' || start[0] == 'D') &&
                 (start[1] == 'e' || start[1] == 'E') &&
                 (start[2] == 'v' || start[2] == 'V')) ||
                len >= size - used - 1)
        {
            return false;
        }
        out[used++] = '/';
        memcpy(out + used, start, len);
        used += len;
    }
    if (used == 0)
    {
        out[used++] = '/';
    }
    out[used] = '\0';
    return true;
}

int usbd_mtp_mount(void)
{
    rt_device_t card = RT_NULL;

    if (sd_mounted)
    {
        return 0;
    }

    /* The MMCSD worker registers the block device after card probing. */
    for (int i = 0; i < MTP_SD_WAIT_ATTEMPTS; i++)
    {
        card = rt_device_find(MTP_SD_DEVICE);
        if (card != RT_NULL && card->type == RT_Device_Class_Block)
        {
            break;
        }
        card = RT_NULL;
        rt_thread_mdelay(MTP_SD_WAIT_MS);
    }
    if (card == RT_NULL)
    {
        rt_kprintf("MTP SD: %s not found, insert a Micro SD card and reset\n", MTP_SD_DEVICE);
        return -1;
    }
    if (dfs_mount(MTP_SD_DEVICE, MTP_SD_MOUNT_POINT, "elm", 0, NULL) != 0)
    {
        rt_kprintf("MTP SD: mount %s failed (errno=%d); card not formatted\n",
                   MTP_SD_DEVICE, rt_get_errno());
        return -1;
    }

    sd_mounted = true;
    rt_kprintf("MTP SD: mounted %s at %s with elm\n", MTP_SD_DEVICE, MTP_SD_MOUNT_POINT);
    return 0;
}

const char *usbd_mtp_fs_root_path(void)
{
    return MTP_SD_MOUNT_POINT;
}

const char *usbd_mtp_fs_description(void)
{
    return "Micro SD (FatFs)";
}

static bool mtp_sd_object_path(const char *name, char *path, size_t size)
{
    return sd_mounted && mtp_sd_path(name, path, size) && strcmp(path, MTP_SD_MOUNT_POINT) != 0;
}

int usbd_mtp_mkdir(const char *name)
{
    char path[DFS_PATH_MAX];

    return mtp_sd_object_path(name, path, sizeof(path)) ? mkdir(path, 0777) : -1;
}

int usbd_mtp_rmdir(const char *name)
{
    char path[DFS_PATH_MAX];

    return mtp_sd_object_path(name, path, sizeof(path)) ? rmdir(path) : -1;
}

MTP_DIR *usbd_mtp_opendir(const char *name)
{
    char path[DFS_PATH_MAX];

    if (!sd_mounted || scan.dir != NULL || !mtp_sd_path(name, path, sizeof(path)))
    {
        return NULL;
    }
    scan.dir = opendir(path);
    if (scan.dir == NULL)
    {
        return NULL;
    }
    scan.root = strcmp(path, MTP_SD_MOUNT_POINT) == 0;
    return (MTP_DIR *)&scan;
}

int usbd_mtp_closedir(MTP_DIR *dir)
{
    int ret;

    if (dir != (MTP_DIR *)&scan || scan.dir == NULL)
    {
        return -1;
    }
    ret = closedir(scan.dir);
    scan.dir = NULL;
    return ret;
}

struct mtp_dirent *usbd_mtp_readdir(MTP_DIR *dir)
{
    struct dirent *entry;

    if (dir != (MTP_DIR *)&scan || scan.dir == NULL)
    {
        return NULL;
    }
    while ((entry = readdir(scan.dir)) != NULL)
    {
        size_t len = strlen(entry->d_name);

        if (strcmp(entry->d_name, ".") == 0 || strcmp(entry->d_name, "..") == 0 ||
                (scan.root && rt_strcasecmp(entry->d_name, "dev") == 0) ||
                len >= sizeof(scan.entry.d_name))
        {
            continue;
        }
        memset(&scan.entry, 0, sizeof(scan.entry));
        memcpy(scan.entry.d_name, entry->d_name, len + 1);
        scan.entry.d_namlen = (uint8_t)len;
        scan.entry.d_reclen = sizeof(scan.entry);
        scan.entry.d_type = entry->d_type == DT_DIR ? 4U : 8U;
        return &scan.entry;
    }
    return NULL;
}

int usbd_mtp_stat(const char *name, struct mtp_stat *buf)
{
    char path[DFS_PATH_MAX];
    struct stat st;

    if (!sd_mounted || buf == NULL || !mtp_sd_path(name, path, sizeof(path)))
    {
        return -1;
    }
    memset(buf, 0, sizeof(*buf));
    if (strcmp(path, MTP_SD_MOUNT_POINT) == 0)
    {
        buf->st_mode = MTP_S_IFDIR | MTP_S_IRWXU;
        return 0;
    }
    if (stat(path, &st) != 0)
    {
        return -1;
    }
    buf->st_mode = S_ISDIR(st.st_mode) ? (MTP_S_IFDIR | MTP_S_IRUSR | MTP_S_IXUSR) :
                   (MTP_S_IFREG | MTP_S_IRUSR);
    if (st.st_mode & S_IWUSR)
    {
        buf->st_mode |= MTP_S_IWUSR;
    }
    buf->st_size = st.st_size;
    return 0;
}

int usbd_mtp_statfs(const char *name, struct mtp_statfs *buf)
{
    char path[DFS_PATH_MAX];
    struct statfs st;

    if (!sd_mounted || buf == NULL || !mtp_sd_path(name, path, sizeof(path)) || statfs(path, &st) != 0)
    {
        return -1;
    }
    buf->f_bsize = st.f_bsize;
    buf->f_blocks = st.f_blocks;
    buf->f_bfree = st.f_bfree;
    return 0;
}

int usbd_mtp_open(const char *name, uint8_t mode)
{
    char path[DFS_PATH_MAX];
    int flags;

    if (!mtp_sd_object_path(name, path, sizeof(path)))
    {
        return -1;
    }
    switch (mode)
    {
    case MTP_O_RDONLY:
        flags = O_RDONLY;
        break;
    case MTP_O_WRONLY:
        flags = O_WRONLY | O_CREAT | O_TRUNC;
        break;
    case MTP_O_RDWR:
        flags = O_RDWR | O_CREAT | O_TRUNC;
        break;
    default:
        return -1;
    }
    return open(path, flags, 0666);
}

int usbd_mtp_close(int fd)
{
    return close(fd);
}

int usbd_mtp_read(int fd, void *buf, size_t len)
{
    return read(fd, buf, len);
}

int usbd_mtp_write(int fd, const void *buf, size_t len)
{
    return write(fd, buf, len);
}

int usbd_mtp_unlink(const char *name)
{
    char path[DFS_PATH_MAX];

    return mtp_sd_object_path(name, path, sizeof(path)) ? unlink(path) : -1;
}

/* These commands notify the host; they do not change SD card contents. */
static void mtp_notify_cmd(int argc, char **argv)
{
    char path[DFS_PATH_MAX];
    int ret;

    if (argc != 3 || !sd_mounted || !mtp_sd_path(argv[2], path, sizeof(path)) ||
            strcmp(path, MTP_SD_MOUNT_POINT) == 0)
    {
        rt_kprintf("usage: mtp_notify_cmd <add|remove|update|refresh> </path>\n");
        return;
    }
    if (strcmp(argv[1], "add") == 0)
    {
        ret = usbd_mtp_notify_object_add(path);
    }
    else if (strcmp(argv[1], "remove") == 0)
    {
        ret = usbd_mtp_notify_object_remove(path);
    }
    else if (strcmp(argv[1], "update") == 0)
    {
        ret = usbd_mtp_notify_object_update(path);
    }
    else if (strcmp(argv[1], "refresh") == 0)
    {
        ret = usbd_mtp_notify_object_remove(path);
        rt_kprintf("notify refresh/remove [%s] ret=%d\n", path, ret);
        if (ret != 0)
        {
            return;
        }
        rt_thread_mdelay(50);
        ret = usbd_mtp_notify_object_add(path);
        rt_kprintf("notify refresh/add [%s] ret=%d\n", path, ret);
        return;
    }
    else
    {
        rt_kprintf("unknown action: %s\n", argv[1]);
        return;
    }
    rt_kprintf("notify %s [%s] ret=%d\n", argv[1], path, ret);
}
MSH_CMD_EXPORT(mtp_notify_cmd, Send MTP notification for an SD card path);
