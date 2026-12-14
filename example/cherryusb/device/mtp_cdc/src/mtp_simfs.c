/*
 * SPDX-FileCopyrightText: 2019-2026 SiFli Technologies(Nanjing) Co., Ltd
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * All Intellectual Property rights in the software belongs to sakumisu.
 *
 *   Licensing information
 *   ---------------------
 *
 *   Licensor:                 sakumisu
 *   Licensed to:
 *   License software version: cherryusb mtp device v1.0
 *   Licensed platform:
 */

#include "usbd_core.h"
#include "usbd_mtp.h"

#include <dfs_posix.h>
#include <dfs_fs.h>
#include "dfs_ramfs.h"

#define MTP_SIMFS_ROOT_PATH "/"
#define MTP_SIMFS_MOUNT_POINT "/"
#define MTP_SIMFS_FS_TYPE "ram"
#define MTP_SIMFS_FILE_NAME "cherryusb.txt"
#define MTP_SIMFS_POOL_SIZE (64U * 1024U)
#define MTP_SIMFS_BLOCK_SIZE 512U

static DIR *s_dir;
static struct dfs_ramfs *s_ramfs;
static bool s_fs_mounted;
static bool s_demo_ready;
static uint32_t s_pool[MTP_SIMFS_POOL_SIZE / sizeof(uint32_t)];

static bool mtp_simfs_is_root_path(const char *path)
{
    const char *tail;

    if (path == NULL)
    {
        return false;
    }

    if (strcmp(path, "0:") == 0)
    {
        return true;
    }

    if (strncmp(path, MTP_SIMFS_ROOT_PATH, strlen(MTP_SIMFS_ROOT_PATH)) != 0)
    {
        return false;
    }

    tail = path + strlen(MTP_SIMFS_ROOT_PATH);
    while (*tail == '/')
    {
        tail++;
    }

    return *tail == '\0';
}

static const char *mtp_simfs_to_host_path(const char *path, char *buffer, size_t buffer_size)
{
    size_t path_len;

    if (path == NULL)
    {
        return NULL;
    }

    while (*path == '/')
    {
        path++;
    }
    path_len = strlen(path);
    if (path_len == 0 || path_len >= RAMFS_NAME_MAX || path_len + 2U > buffer_size ||
            strchr(path, '/') != NULL || strcmp(path, ".") == 0 || strcmp(path, "..") == 0 ||
            strcmp(path, "0:") == 0)
    {
        return NULL;
    }

    buffer[0] = '/';
    memcpy(buffer + 1, path, path_len + 1U);
    return buffer;
}

/* Call with the DFS lock held to keep the mount stable during path operations.
 * This does not serialize RAMFS directory changes made by other DFS clients. */
static bool mtp_simfs_owns_path(const char *path)
{
    struct dfs_filesystem *fs = dfs_filesystem_lookup(path);

    return s_fs_mounted && fs != NULL && fs->data == s_ramfs;
}

static uint32_t mtp_simfs_to_mtp_mode(mode_t mode)
{
    if (S_ISDIR(mode))
    {
        return MTP_S_IFDIR | MTP_S_IRUSR | MTP_S_IRGRP | MTP_S_IROTH |
               MTP_S_IXUSR | MTP_S_IXGRP | MTP_S_IXOTH;
    }

    return MTP_S_IFREG | MTP_S_IRUSR | MTP_S_IRGRP | MTP_S_IROTH |
           MTP_S_IWUSR | MTP_S_IWGRP | MTP_S_IWOTH;
}

/*
 * The pool is the only storage this example offers. It never shares the
 * application's root volume: the MTP callbacks would expose that volume to
 * the host, and the demo file is opened with O_TRUNC on every boot.
 *
 * dfs_ramfs_create() registers a semaphore for the pool's memory heap and
 * detaches only the heap object from the system list, so building a second
 * ramfs over the same pool trips RT_ASSERT(obj != object) inside
 * rt_object_init(). Keep the object and let a retry redo the mount only.
 */
static int mtp_simfs_mount_storage(void)
{
    if (s_ramfs == NULL)
    {
        s_ramfs = dfs_ramfs_create((rt_uint8_t *)s_pool, sizeof(s_pool));
        if (s_ramfs == NULL)
        {
            rt_kprintf("mtp: create ram fs failed\n");
            return -1;
        }
    }

    if (dfs_mount(RT_NULL, MTP_SIMFS_MOUNT_POINT, MTP_SIMFS_FS_TYPE, 0, s_ramfs) != 0)
    {
        rt_kprintf("mtp: mount ram fs failed\n");
        return -1;
    }

    return 0;
}

static int mtp_simfs_create_demo_file(void)
{
    static const char demo_path[] = "/" MTP_SIMFS_FILE_NAME;
    static const char demo_content[] = "CherryUSB MTP test file\r\n";
    int fd;
    int result;

    if (!mtp_simfs_owns_path(demo_path))
    {
        return -1;
    }
    fd = open(demo_path, O_WRONLY | O_CREAT | O_TRUNC, 0);
    if (fd < 0)
    {
        return -1;
    }

    result = write(fd, demo_content, sizeof(demo_content) - 1U);
    if (result != (int)(sizeof(demo_content) - 1U))
    {
        close(fd);
        return -1;
    }

    return close(fd);
}

const char *usbd_mtp_fs_root_path(void)
{
    return MTP_SIMFS_ROOT_PATH;
}

const char *usbd_mtp_fs_description(void)
{
    return "CherryUSB MTP RAM fs volume";
}

/*
 * ramfs is flat. dfs_ramfs_lookup() compares the whole remaining path against a
 * single entry name, dfs_ramfs_open() rejects O_DIRECTORY | O_CREAT, and
 * dfs_ramfs_getdents() only enumerates the mount point, so a folder can neither
 * be created nor looked up again. Answer the request as unsupported instead of
 * forwarding it to mkdir()/rmdir(), which would only fail with -ENOSPC.
 */
int usbd_mtp_mkdir(const char *path)
{
    rt_kprintf("mtp: folder %s not created, the ram fs has no folder support\n",
               path != RT_NULL ? path : "(null)");
    return -1;
}

int usbd_mtp_rmdir(const char *path)
{
    rt_kprintf("mtp: folder %s not removed, the ram fs has no folder support\n",
               path != RT_NULL ? path : "(null)");
    return -1;
}

MTP_DIR *usbd_mtp_opendir(const char *name)
{
    MTP_DIR *dir = NULL;

    if (!mtp_simfs_is_root_path(name))
    {
        return NULL;
    }

    dfs_lock();
    if (s_dir == NULL && mtp_simfs_owns_path(MTP_SIMFS_MOUNT_POINT))
    {
        s_dir = opendir(MTP_SIMFS_MOUNT_POINT);
        dir = (MTP_DIR *)s_dir;
    }
    dfs_unlock();
    return dir;
}

int usbd_mtp_closedir(MTP_DIR *dir)
{
    int result = -1;

    dfs_lock();
    if (dir != NULL && dir == (MTP_DIR *)s_dir)
    {
        result = closedir(s_dir);
        s_dir = NULL;
    }
    dfs_unlock();
    return result;
}

struct mtp_dirent *usbd_mtp_readdir(MTP_DIR *dir)
{
    static struct mtp_dirent entry;
    char host_path[DFS_PATH_MAX];
    struct dirent *dirent;
    struct mtp_dirent *result = NULL;

    dfs_lock();
    if (dir != NULL && dir == (MTP_DIR *)s_dir && mtp_simfs_owns_path(MTP_SIMFS_MOUNT_POINT))
    {
        while ((dirent = readdir(s_dir)) != NULL)
        {
            if (memchr(dirent->d_name, '\0', sizeof(dirent->d_name)) == NULL ||
                    mtp_simfs_to_host_path(dirent->d_name, host_path, sizeof(host_path)) == NULL ||
                    !mtp_simfs_owns_path(host_path))
            {
                continue;
            }

            memset(&entry, 0, sizeof(entry));
            strncpy(entry.d_name, dirent->d_name, sizeof(entry.d_name) - 1U);
            entry.d_namlen = (uint8_t)strlen(entry.d_name);
            entry.d_reclen = sizeof(entry);
            entry.d_type = 8U; /* Regular file in MTP's dirent format. */
            result = &entry;
            break;
        }
    }
    dfs_unlock();
    return result;
}

int usbd_mtp_stat(const char *path, struct mtp_stat *buf)
{
    char host_path[DFS_PATH_MAX];
    struct stat st;
    int result = -1;

    if (buf == NULL)
    {
        return -1;
    }

    memset(buf, 0, sizeof(*buf));

    if (mtp_simfs_is_root_path(path))
    {
        struct mtp_statfs fs_stat;

        if (usbd_mtp_statfs(path, &fs_stat) != 0)
        {
            return -1;
        }
        buf->st_mode = MTP_S_IFDIR | MTP_S_IRUSR | MTP_S_IRGRP | MTP_S_IROTH |
                       MTP_S_IXUSR | MTP_S_IXGRP | MTP_S_IXOTH;
        buf->st_blksize = fs_stat.f_bsize ? fs_stat.f_bsize : MTP_SIMFS_BLOCK_SIZE;
        buf->st_blocks = fs_stat.f_blocks;
        return 0;
    }

    path = mtp_simfs_to_host_path(path, host_path, sizeof(host_path));
    dfs_lock();
    if (path != NULL && mtp_simfs_owns_path(path) && stat(path, &st) == 0)
    {
        buf->st_mode = mtp_simfs_to_mtp_mode(st.st_mode);
        buf->st_size = (size_t)st.st_size;
        buf->st_blksize = MTP_SIMFS_BLOCK_SIZE;
        buf->st_blocks = buf->st_size == 0 ? 0 : (buf->st_size - 1U) / MTP_SIMFS_BLOCK_SIZE + 1U;
        result = 0;
    }
    dfs_unlock();
    return result;
}

int usbd_mtp_statfs(const char *path, struct mtp_statfs *buf)
{
    struct statfs st;
    int result = -1;

    if (buf == NULL || !mtp_simfs_is_root_path(path))
    {
        return -1;
    }

    dfs_lock();
    if (mtp_simfs_owns_path(MTP_SIMFS_MOUNT_POINT) && statfs(MTP_SIMFS_MOUNT_POINT, &st) == 0)
    {
        buf->f_bsize = st.f_bsize;
        buf->f_blocks = st.f_blocks;
        buf->f_bfree = st.f_bfree;
        result = 0;
    }
    dfs_unlock();
    return result;
}

int usbd_mtp_open(const char *path, uint8_t mode)
{
    char host_path[DFS_PATH_MAX];
    int flags;
    int fd = -1;

    path = mtp_simfs_to_host_path(path, host_path, sizeof(host_path));
    if (path == NULL)
    {
        rt_kprintf("mtp: only root-level files can be opened\n");
        return -1;
    }

    if (mode == MTP_O_RDONLY)
    {
        flags = O_RDONLY;
    }
    else if (mode == MTP_O_WRONLY)
    {
        flags = O_WRONLY | O_CREAT | O_TRUNC;
    }
    else if (mode == MTP_O_RDWR)
    {
        flags = O_RDWR | O_CREAT | O_TRUNC;
    }
    else
    {
        return -1;
    }

    dfs_lock();
    if (mtp_simfs_owns_path(path))
    {
        fd = open(path, flags, 0);
    }
    dfs_unlock();
    return fd;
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

int usbd_mtp_unlink(const char *path)
{
    char host_path[DFS_PATH_MAX];
    int result = -1;

    path = mtp_simfs_to_host_path(path, host_path, sizeof(host_path));
    if (path == NULL)
    {
        rt_kprintf("mtp: only root-level files can be removed\n");
        return -1;
    }

    dfs_lock();
    if (mtp_simfs_owns_path(path))
    {
        result = unlink(path);
    }
    dfs_unlock();
    return result;
}

int usbd_mtp_mount(void)
{
    int result = -1;

    if (!s_fs_mounted)
    {
        if (mtp_simfs_mount_storage() != 0)
        {
            return -1;
        }
        s_fs_mounted = true;
    }

    dfs_lock();
    if (!mtp_simfs_owns_path(MTP_SIMFS_MOUNT_POINT))
    {
        rt_kprintf("mtp: mount ram fs failed\n");
    }
    else if (s_demo_ready || mtp_simfs_create_demo_file() == 0)
    {
        s_demo_ready = true;
        result = 0;
    }
    else
    {
        rt_kprintf("mtp: create demo file failed\n");
    }
    dfs_unlock();
    return result;
}