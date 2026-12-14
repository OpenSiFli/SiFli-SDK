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

struct mtp_simfs_dir
{
    DIR *dir;
    char path[DFS_PATH_MAX];
};

static struct mtp_simfs_dir s_dir;
static struct dfs_ramfs *s_ramfs;
static bool s_fs_mounted;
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

    if (path == NULL || buffer == NULL || buffer_size == 0U)
    {
        return NULL;
    }

    if (mtp_simfs_is_root_path(path))
    {
        if (buffer_size < sizeof(MTP_SIMFS_MOUNT_POINT))
        {
            return NULL;
        }

        strcpy(buffer, MTP_SIMFS_MOUNT_POINT);
        return buffer;
    }

    if (strncmp(path, MTP_SIMFS_ROOT_PATH, strlen(MTP_SIMFS_ROOT_PATH)) == 0)
    {
        path += strlen(MTP_SIMFS_ROOT_PATH);
        while (*path == '/')
        {
            path++;
        }
    }
    else if (path[0] == '/')
    {
        path++;
    }

    if (*path == '\0')
    {
        if (buffer_size < sizeof(MTP_SIMFS_MOUNT_POINT))
        {
            return NULL;
        }

        strcpy(buffer, MTP_SIMFS_MOUNT_POINT);
        return buffer;
    }

    path_len = strlen(path);
    if (strlen(MTP_SIMFS_MOUNT_POINT) + 1U + path_len + 1U > buffer_size)
    {
        return NULL;
    }

    strcpy(buffer, MTP_SIMFS_MOUNT_POINT);
    if (buffer[strlen(buffer) - 1U] != '/')
    {
        strcat(buffer, "/");
    }
    strcat(buffer, path);
    return buffer;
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

static uint8_t mtp_simfs_to_dtype(mode_t mode)
{
    return S_ISDIR(mode) ? 4U : 8U;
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

/*
 * ramfs holds one flat level of entries. dfs_ramfs_open() stores the whole
 * remaining path as the entry name, dfs_ramfs_lookup() compares that name as
 * one string, and dfs_ramfs_unlink() does not exempt the mount point, so a
 * path that normalises onto "/" would free the root node embedded in the
 * pool. Accept nothing but a single leaf name that fits an entry.
 */
static bool mtp_simfs_is_leaf_path(const char *host_path)
{
    const char *name;
    size_t len;

    if (host_path == NULL || host_path[0] != '/')
    {
        return false;
    }

    name = host_path + 1;
    len = strlen(name);
    if (len == 0U || len >= RAMFS_NAME_MAX)
    {
        return false;
    }

    if (strchr(name, '/') != NULL)
    {
        return false;
    }

    return strcmp(name, ".") != 0 && strcmp(name, "..") != 0;
}

static int mtp_simfs_create_demo_file(void)
{
    static const char demo_path[] = "/" MTP_SIMFS_FILE_NAME;
    static const char demo_content[] = "CherryUSB MTP test file\r\n";
    int fd;
    int result;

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
    char host_path[DFS_PATH_MAX];

    if (!s_fs_mounted)
    {
        return NULL;
    }

    name = mtp_simfs_to_host_path(name, host_path, sizeof(host_path));
    if (name == NULL)
    {
        return NULL;
    }

    s_dir.dir = opendir(name);
    if (s_dir.dir == NULL)
    {
        return NULL;
    }

    strncpy(s_dir.path, name, sizeof(s_dir.path) - 1U);
    s_dir.path[sizeof(s_dir.path) - 1U] = '\0';
    return (MTP_DIR *)&s_dir;
}

int usbd_mtp_closedir(MTP_DIR *dir)
{
    struct mtp_simfs_dir *simfs_dir = (struct mtp_simfs_dir *)dir;

    if (simfs_dir == NULL || simfs_dir->dir == NULL)
    {
        return -1;
    }

    simfs_dir->path[0] = '\0';
    return closedir(simfs_dir->dir);
}

struct mtp_dirent *usbd_mtp_readdir(MTP_DIR *dir)
{
    static struct mtp_dirent entry;
    char host_path[DFS_PATH_MAX];
    struct mtp_simfs_dir *simfs_dir = (struct mtp_simfs_dir *)dir;
    struct dirent *dirent;
    struct stat st;

    if (simfs_dir == NULL || simfs_dir->dir == NULL)
    {
        return NULL;
    }

    for (;;)
    {
        dirent = readdir(simfs_dir->dir);
        if (dirent == NULL)
        {
            return NULL;
        }

        if (strcmp(dirent->d_name, ".") != 0 && strcmp(dirent->d_name, "..") != 0)
        {
            break;
        }
    }

    memset(&entry, 0, sizeof(entry));
    strncpy(entry.d_name, dirent->d_name, sizeof(entry.d_name) - 1U);
    entry.d_name[sizeof(entry.d_name) - 1U] = '\0';
    entry.d_namlen = (uint8_t)strlen(entry.d_name);
    entry.d_reclen = sizeof(entry);

    if (strlen(simfs_dir->path) + 1U + strlen(dirent->d_name) + 1U <= sizeof(host_path))
    {
        strcpy(host_path, simfs_dir->path);
        if (host_path[strlen(host_path) - 1U] != '/')
        {
            strcat(host_path, "/");
        }
        strcat(host_path, dirent->d_name);

        if (stat(host_path, &st) == 0)
        {
            entry.d_type = mtp_simfs_to_dtype(st.st_mode);
        }
        else
        {
            entry.d_type = dirent->d_type;
        }
    }
    else
    {
        entry.d_type = dirent->d_type;
    }

    return &entry;
}

int usbd_mtp_stat(const char *path, struct mtp_stat *buf)
{
    char host_path[DFS_PATH_MAX];
    struct stat st;

    if (buf == NULL)
    {
        return -1;
    }

    memset(buf, 0, sizeof(*buf));

    if (mtp_simfs_is_root_path(path))
    {
        struct statfs fs_stat;

        buf->st_mode = MTP_S_IFDIR | MTP_S_IRUSR | MTP_S_IRGRP | MTP_S_IROTH |
                       MTP_S_IXUSR | MTP_S_IXGRP | MTP_S_IXOTH;
        buf->st_blksize = MTP_SIMFS_BLOCK_SIZE;
        buf->st_blocks = 0;
        if (statfs(MTP_SIMFS_MOUNT_POINT, &fs_stat) == 0)
        {
            buf->st_blksize = fs_stat.f_bsize ? (size_t)fs_stat.f_bsize : MTP_SIMFS_BLOCK_SIZE;
            buf->st_blocks = (size_t)fs_stat.f_blocks;
        }
        return 0;
    }

    path = mtp_simfs_to_host_path(path, host_path, sizeof(host_path));
    if (path == NULL || stat(path, &st) != 0)
    {
        return -1;
    }

    buf->st_mode = mtp_simfs_to_mtp_mode(st.st_mode);
    buf->st_size = (size_t)st.st_size;
    buf->st_blksize = st.st_blksize ? (size_t)st.st_blksize : MTP_SIMFS_BLOCK_SIZE;
    buf->st_blocks = st.st_blocks ? (size_t)st.st_blocks : (st.st_size ? (((size_t)st.st_size - 1U) / MTP_SIMFS_BLOCK_SIZE + 1U) : 0U);
    return 0;
}

int usbd_mtp_statfs(const char *path, struct mtp_statfs *buf)
{
    char host_path[DFS_PATH_MAX];
    struct statfs st;

    if (buf == NULL)
    {
        return -1;
    }

    path = mtp_simfs_to_host_path(path, host_path, sizeof(host_path));
    if (path == NULL || statfs(path, &st) != 0)
    {
        return -1;
    }

    buf->f_bsize = st.f_bsize;
    buf->f_blocks = st.f_blocks;
    buf->f_bfree = st.f_bfree;
    return 0;
}

int usbd_mtp_open(const char *path, uint8_t mode)
{
    char host_path[DFS_PATH_MAX];
    int flags;

    path = mtp_simfs_to_host_path(path, host_path, sizeof(host_path));
    if (!mtp_simfs_is_leaf_path(path))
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

    return open(path, flags, 0);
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

    path = mtp_simfs_to_host_path(path, host_path, sizeof(host_path));
    if (!mtp_simfs_is_leaf_path(path))
    {
        rt_kprintf("mtp: only root-level files can be removed\n");
        return -1;
    }

    return unlink(path);
}

void usbd_mtp_mount()
{
    if (s_fs_mounted)
    {
        return;
    }

    if (mtp_simfs_mount_storage() != 0)
    {
        return;
    }

    s_fs_mounted = true;
    (void)mtp_simfs_create_demo_file();
}