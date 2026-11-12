/*
 * SPDX-FileCopyrightText: 2024-2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>
#include <stdlib.h>
#include <limits.h>
#include <unistd.h>
#include <dirent.h>
#include <time.h>
#include <assert.h>
#include <inttypes.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/lock.h>
#include <sys/stat.h>
#include <sys/time.h>
#include "esp_vfs_fat.h"
#ifdef CONFIG_VFS_SUPPORT_DIR
#include <sys/queue.h>
#endif
#include "esp_vfs.h"
#include "esp_log.h"
#include "ff.h"
#include "esp_jrnl.h"

#define F_WRITE_MALLOC_ZEROING_BUF_SIZE_LIMIT 512

#if !defined(FILENAME_MAX)
#define FILENAME_MAX 255
#endif

/* Plain copy of VFS component file APIs (esp-idf/components/fatfs/vfs/vfs_fat.c)
 * This is to avoid changes in IDF/VFS that would be necessary for interception of the journaling mechanism
 * This part needs to be synchronised with the source file, can be done in copy&paste manner
 * The VFS APIs are called from within their journaled variants defined below in this file
 * VFS APIs copy section is defined between 'VFS API begin ===>' and '<=== VFS API end' markers
 */

/* VFS API begin ===> */

#ifdef CONFIG_VFS_SUPPORT_DIR
struct cached_data {
    FILINFO cached_fileinfo;
    char *cached_file_path;
    size_t cached_file_path_size;
};

typedef struct vfs_fat_dir_t {
    DIR dir;
    long offset;
    FF_DIR ffdir;
    FILINFO filinfo;
    struct dirent cur_dirent;
    const char *dir_path;
    struct cached_data cached_data;
    SLIST_ENTRY(vfs_fat_dir_t) open_dirs_entry;
    char path_buf[]; /* dir_path, then room for one cached entry path */
} vfs_fat_dir_t;

SLIST_HEAD(vfs_fat_open_dirs, vfs_fat_dir_t);
#endif // CONFIG_VFS_SUPPORT_DIR

typedef struct {
    char fat_drive[8];  /* FAT drive name */
    char base_path[ESP_VFS_PATH_MAX];   /* base path in VFS where partition is registered */
    size_t max_files;   /* max number of simultaneously open files; size of files[] array */
    _lock_t lock;       /* guard for access to this structure */
    FATFS fs;           /* fatfs library FS structure */
    char tmp_path_buf[FILENAME_MAX+3];  /* temporary buffer used to prepend drive name to the path */
    char tmp_path_buf2[FILENAME_MAX+3]; /* as above; used in functions which take two path arguments */
    uint32_t *flags; /* file descriptor flags, array of max_files size */
#if FF_USE_DYN_BUFFER
    uint8_t *heap_win; /* volume window; FATFS.win is a pointer in this configuration */
#endif
#if FF_USE_LFN == 3
    void *heap_lfn; /* long-file-name work buffer owned by this context */
#endif
#ifdef CONFIG_VFS_SUPPORT_DIR
    struct vfs_fat_open_dirs open_dirs; /* list of open directory streams */
#endif
    FIL files[];   /* array with max_files entries; must be the final member of the structure */
} vfs_fat_ctx_t;

/* Date and time storage formats in FAT */
typedef union {
    struct {
        uint16_t mday : 5;  /* Day of month, 1 - 31 */
        uint16_t mon : 4;   /* Month, 1 - 12 */
        uint16_t year : 7;  /* Year, counting from 1980. E.g. 37 for 2017 */
    };
    uint16_t as_int;
} fat_date_t;

typedef union {
    struct {
        uint16_t sec : 5;   /* Seconds divided by 2. E.g. 21 for 42 seconds */
        uint16_t min : 6;   /* Minutes, 0 - 59 */
        uint16_t hour : 5;  /* Hour, 0 - 23 */
    };
    uint16_t as_int;
} fat_time_t;

static const char* TAG = "vfs_jrnl_fat";

static ssize_t vfs_fat_write(void* p, int fd, const void * data, size_t size);
static off_t vfs_fat_lseek(void* p, int fd, off_t size, int mode);
static ssize_t vfs_fat_read(void* ctx, int fd, void * dst, size_t size);
static ssize_t vfs_fat_pread(void *ctx, int fd, void *dst, size_t size, off_t offset);
static ssize_t vfs_fat_pwrite(void *ctx, int fd, const void *src, size_t size, off_t offset);
static int vfs_fat_open(void* ctx, const char * path, int flags, int mode);
static int vfs_fat_close(void* ctx, int fd);
static int vfs_fat_fstat(void* ctx, int fd, struct stat * st);
static int vfs_fat_fsync(void* ctx, int fd);
static int vfs_fat_fcntl(void* ctx, int fd, int cmd, int arg);
#ifdef CONFIG_VFS_SUPPORT_DIR
static int vfs_fat_stat(void* ctx, const char * path, struct stat * st);
static int vfs_fat_link(void* ctx, const char* n1, const char* n2);
static int vfs_fat_unlink(void* ctx, const char *path);
static int vfs_fat_rename(void* ctx, const char *src, const char *dst);
static DIR* vfs_fat_opendir(void* ctx, const char* name);
static struct dirent* vfs_fat_readdir(void* ctx, DIR* pdir);
static int vfs_fat_readdir_r(void* ctx, DIR* pdir, struct dirent* entry, struct dirent** out_dirent);
static long vfs_fat_telldir(void* ctx, DIR* pdir);
static void vfs_fat_seekdir(void* ctx, DIR* pdir, long offset);
static int vfs_fat_closedir(void* ctx, DIR* pdir);
static int vfs_fat_mkdir(void* ctx, const char* name, mode_t mode);
static int vfs_fat_rmdir(void* ctx, const char* name);
static int vfs_fat_access(void* ctx, const char *path, int amode);
static int vfs_fat_truncate(void* ctx, const char *path, off_t length);
static int vfs_fat_ftruncate(void* ctx, int fd, off_t length);
static int vfs_fat_utime(void* ctx, const char *path, const struct utimbuf *times);
#endif // CONFIG_VFS_SUPPORT_DIR
static int fresult_to_errno(FRESULT fr);

static vfs_fat_ctx_t* s_fat_ctxs[FF_VOLUMES] = { NULL };
//backwards-compatibility with esp_vfs_fat_unregister()
static vfs_fat_ctx_t* s_fat_ctx = NULL;


static size_t find_context_index_by_path(const char* base_path)
{
    for(size_t i=0; i<FF_VOLUMES; i++) {
        if (s_fat_ctxs[i] && !strcmp(s_fat_ctxs[i]->base_path, base_path)) {
            return i;
        }
    }
    return FF_VOLUMES;
}

static size_t find_unused_context_index(void)
{
    for(size_t i=0; i<FF_VOLUMES; i++) {
        if (!s_fat_ctxs[i]) {
            return i;
        }
    }
    return FF_VOLUMES;
}

static int get_next_fd(vfs_fat_ctx_t* fat_ctx)
{
    for (size_t i = 0; i < fat_ctx->max_files; ++i) {
        if (fat_ctx->files[i].obj.fs == NULL) {
            return (int) i;
        }
    }
    return -1;
}

static int fat_mode_conv(int m)
{
    int res = 0;
    int acc_mode = m & O_ACCMODE;
    if (acc_mode == O_RDONLY) {
        res |= FA_READ;
    } else if (acc_mode == O_WRONLY) {
        res |= FA_WRITE;
    } else if (acc_mode == O_RDWR) {
        res |= FA_READ | FA_WRITE;
    }
    if ((m & O_CREAT) && (m & O_EXCL)) {
        res |= FA_CREATE_NEW;
    } else if ((m & O_CREAT) && (m & O_TRUNC)) {
        res |= FA_CREATE_ALWAYS;
    } else if ((m & O_APPEND) || (m & O_CREAT)) {
        res |= FA_OPEN_ALWAYS;
    } else {
        res |= FA_OPEN_EXISTING;
    }
    return res;
}

static int fresult_to_errno(FRESULT fr)
{
    switch(fr) {
        case FR_DISK_ERR:       return EIO;
        case FR_INT_ERR:        return EIO;
        case FR_NOT_READY:      return ENODEV;
        case FR_NO_FILE:        return ENOENT;
        case FR_NO_PATH:        return ENOENT;
        case FR_INVALID_NAME:   return EINVAL;
        case FR_DENIED:         return EACCES;
        case FR_EXIST:          return EEXIST;
        case FR_INVALID_OBJECT: return EBADF;
        case FR_WRITE_PROTECTED: return EACCES;
        case FR_INVALID_DRIVE:  return ENXIO;
        case FR_NOT_ENABLED:    return ENODEV;
        case FR_NO_FILESYSTEM:  return ENODEV;
        case FR_MKFS_ABORTED:   return EINTR;
        case FR_TIMEOUT:        return ETIMEDOUT;
        case FR_LOCKED:         return EACCES;
        case FR_NOT_ENOUGH_CORE: return ENOMEM;
        case FR_TOO_MANY_OPEN_FILES: return ENFILE;
        case FR_INVALID_PARAMETER: return EINVAL;
        case FR_OK: return 0;
    }
    assert(0 && "unhandled FRESULT");
    return ENOTSUP;
}

/* A temporary FIL, not one of the context slots, needs its own sector window. */
static bool fil_prepare(FIL *file)
{
#if !FF_FS_TINY && FF_USE_DYN_BUFFER
    file->buf = ff_memalloc(FF_MAX_SS);
    return file->buf != NULL;
#else
    (void) file;
    return true;
#endif
}

static void fil_release(FIL *file)
{
#if !FF_FS_TINY && FF_USE_DYN_BUFFER
    if (file != NULL) {
        ff_memfree(file->buf);
        file->buf = NULL;
    }
#endif
    free(file);
}

static void file_cleanup(vfs_fat_ctx_t* ctx, int fd)
{
#if !FF_FS_TINY && FF_USE_DYN_BUFFER
    BYTE *sector_window = ctx->files[fd].buf;
#endif
    memset(&ctx->files[fd], 0, sizeof(FIL));
#if !FF_FS_TINY && FF_USE_DYN_BUFFER
    ctx->files[fd].buf = sector_window;
#endif
}

/**
 * @brief Prepend drive letters to path names
 * This function returns new path path pointers, pointing to a temporary buffer
 * inside ctx.
 * @note Call this function with ctx->lock acquired. Paths are valid while the
 *       lock is held.
 * @param ctx vfs_fat_ctx_t context
 * @param[in,out] path as input, pointer to the path; as output, pointer to the new path
 * @param[in,out] path2 as input, pointer to the path; as output, pointer to the new path
 */
static void prepend_drive_to_path(vfs_fat_ctx_t * ctx, const char ** path, const char ** path2){
    snprintf(ctx->tmp_path_buf, sizeof(ctx->tmp_path_buf), "%s%s", ctx->fat_drive, *path);
    *path = ctx->tmp_path_buf;
    if(path2){
        snprintf(ctx->tmp_path_buf2, sizeof(ctx->tmp_path_buf2), "%s%s", ((vfs_fat_ctx_t*)ctx)->fat_drive, *path2);
        *path2 = ctx->tmp_path_buf2;
    }
}

static int vfs_fat_open(void* ctx, const char * path, int flags, int mode)
{
    ESP_LOGV(TAG, "%s: path=\"%s\", flags=%x, mode=%x", __func__, path, flags, mode);
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    _lock_acquire(&fat_ctx->lock);
    prepend_drive_to_path(fat_ctx, &path, NULL);
    int fd = get_next_fd(fat_ctx);
    if (fd < 0) {
        _lock_release(&fat_ctx->lock);
        ESP_LOGE(TAG, "open: no free file descriptors");
        errno = ENFILE;
        return -1;
    }

    FRESULT res = f_open(&fat_ctx->files[fd], path, fat_mode_conv(flags));
    if (res != FR_OK) {
        file_cleanup(fat_ctx, fd);
        _lock_release(&fat_ctx->lock);
        ESP_LOGD(TAG, "%s: fresult=%d", __func__, res);
        errno = fresult_to_errno(res);
        return -1;
    }

#ifdef CONFIG_FATFS_USE_FASTSEEK
    FIL* file = &fat_ctx->files[fd];
    //fast-seek is only allowed in read mode, since file cannot be expanded
    //to use it.
    if(!(fat_mode_conv(flags) & (FA_WRITE))) {
        DWORD *clmt_mem =  ff_memalloc(sizeof(DWORD) * CONFIG_FATFS_FAST_SEEK_BUFFER_SIZE);
        if (clmt_mem == NULL) {
            f_close(file);
            file_cleanup(fat_ctx, fd);
            _lock_release(&fat_ctx->lock);
            ESP_LOGE(TAG, "open: Failed to pre-allocate CLMT buffer for fast-seek");
            errno = ENOMEM;
            return -1;
        }

        file->cltbl = clmt_mem;
        file->cltbl[0] = CONFIG_FATFS_FAST_SEEK_BUFFER_SIZE;
        res = f_lseek(file, CREATE_LINKMAP);
        ESP_LOGD(TAG, "%s: fast-seek has: %s",
                __func__,
                (res == FR_OK) ? "activated" : "failed");
        if(res != FR_OK) {
            ESP_LOGW(TAG, "%s: fast-seek not activated reason code: %d",
                    __func__, res);
            //If linkmap creation fails, fallback to the non fast seek.
            ff_memfree(file->cltbl);
            file->cltbl = NULL;
        }
    } else {
        file->cltbl = NULL;
    }
#endif

    // O_APPEND need to be stored because it is not compatible with FA_OPEN_APPEND:
    //  - FA_OPEN_APPEND means to jump to the end of file only after open()
    //  - O_APPEND means to jump to the end only before each write()
    // Other VFS drivers handles O_APPEND well (to the best of my knowledge),
    // therefore this flag is stored here (at this VFS level) in order to save
    // memory.
    fat_ctx->flags[fd] = (flags & (O_APPEND | O_ACCMODE));
    _lock_release(&fat_ctx->lock);
    return fd;
}

static ssize_t vfs_fat_write(void* ctx, int fd, const void * data, size_t size)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    FIL* file = &fat_ctx->files[fd];
    FRESULT res;
    _lock_acquire(&fat_ctx->lock);
    if (fat_ctx->flags[fd] & O_APPEND) {
        if ((res = f_lseek(file, f_size(file))) != FR_OK) {
            ESP_LOGD(TAG, "%s: fresult=%d", __func__, res);
            errno = fresult_to_errno(res);
            _lock_release(&fat_ctx->lock);
            return -1;
        }
    }
    UINT written = 0;
    res = f_write(file, data, size, &written);
    if (((written == 0) && (size != 0)) && (res == 0)) {
        errno = ENOSPC;
        _lock_release(&fat_ctx->lock);
        return -1;
    }
    if (res != FR_OK) {
        ESP_LOGD(TAG, "%s: fresult=%d", __func__, res);
        errno = fresult_to_errno(res);
        if (written == 0) {
            _lock_release(&fat_ctx->lock);
            return -1;
        }
    }

#if CONFIG_FATFS_IMMEDIATE_FSYNC
    if (written > 0) {
        res = f_sync(file);
        if (res != FR_OK) {
            ESP_LOGD(TAG, "%s: fresult=%d", __func__, res);
            errno = fresult_to_errno(res);
            _lock_release(&fat_ctx->lock);
            return -1;
        }
     }
#endif
    _lock_release(&fat_ctx->lock);
    return written;
}

static ssize_t vfs_fat_read(void* ctx, int fd, void * dst, size_t size)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    FIL* file = &fat_ctx->files[fd];
    UINT read = 0;
    _lock_acquire(&fat_ctx->lock);
    FRESULT res = f_read(file, dst, size, &read);
    if (res != FR_OK) {
        ESP_LOGD(TAG, "%s: fresult=%d", __func__, res);
        errno = fresult_to_errno(res);
        if (read == 0) {
            _lock_release(&fat_ctx->lock);
            return -1;
        }
    }
    _lock_release(&fat_ctx->lock);
    return read;
}

static ssize_t vfs_fat_pread(void *ctx, int fd, void *dst, size_t size, off_t offset)
{
    ssize_t ret = -1;
    vfs_fat_ctx_t *fat_ctx = (vfs_fat_ctx_t *) ctx;
    _lock_acquire(&fat_ctx->lock);
    FIL *file = &fat_ctx->files[fd];
    const off_t prev_pos = f_tell(file);

    FRESULT f_res = f_lseek(file, offset);

    if (f_res != FR_OK) {
        ESP_LOGD(TAG, "%s: fresult=%d", __func__, f_res);
        errno = fresult_to_errno(f_res);
        goto pread_release;
    }

    UINT read = 0;
    f_res = f_read(file, dst, size, &read);
    if (f_res == FR_OK) {
        ret = read;
    } else {
        ESP_LOGD(TAG, "%s: fresult=%d", __func__, f_res);
        errno = fresult_to_errno(f_res);
        // No return yet - need to restore previous position
    }

    f_res = f_lseek(file, prev_pos);
    if (f_res != FR_OK) {
        ESP_LOGD(TAG, "%s: fresult=%d", __func__, f_res);
        if (ret >= 0) {
            errno = fresult_to_errno(f_res);
        } // else f_read failed so errno shouldn't be overwritten
        ret = -1; // in case the read was successful but the seek wasn't
    }

pread_release:
    _lock_release(&fat_ctx->lock);
    return ret;
}

static ssize_t vfs_fat_pwrite(void *ctx, int fd, const void *src, size_t size, off_t offset)
{
    ssize_t ret = -1;
    vfs_fat_ctx_t *fat_ctx = (vfs_fat_ctx_t *) ctx;
    _lock_acquire(&fat_ctx->lock);
    FIL *file = &fat_ctx->files[fd];
    const off_t prev_pos = f_tell(file);

    FRESULT f_res = f_lseek(file, offset);

    if (f_res != FR_OK) {
        ESP_LOGD(TAG, "%s: fresult=%d", __func__, f_res);
        errno = fresult_to_errno(f_res);
        goto pwrite_release;
    }

    UINT wr = 0;
    f_res = f_write(file, src, size, &wr);
    if (((wr == 0) && (size != 0)) && (f_res == 0)) {
        errno = ENOSPC;
        ret = -1;
        FRESULT seek_res = f_lseek(file, prev_pos);
        if (seek_res != FR_OK) {
            ESP_LOGE(TAG, "%s: f_lseek restore after ENOSPC write failed (fresult=%d)", __func__, seek_res);
        }
        goto pwrite_release;
    }
    if (f_res == FR_OK) {
        ret = wr;
    } else {
        ESP_LOGD(TAG, "%s: fresult=%d", __func__, f_res);
        errno = fresult_to_errno(f_res);
        // No return yet - need to restore previous position
    }

    f_res = f_lseek(file, prev_pos);
    if (f_res != FR_OK) {
        ESP_LOGD(TAG, "%s: fresult=%d", __func__, f_res);
        if (ret >= 0) {
            errno = fresult_to_errno(f_res);
        } // else f_write failed so errno shouldn't be overwritten
        ret = -1; // in case the write was successful but the seek wasn't
    }

#if CONFIG_FATFS_IMMEDIATE_FSYNC
    if (wr > 0) {
        FRESULT f_res2 = f_sync(file); // We need new result to check whether we can overwrite errno
        if (f_res2 != FR_OK) {
            ESP_LOGD(TAG, "%s: fresult=%d", __func__, f_res2);
            if (f_res == FR_OK)
                errno = fresult_to_errno(f_res2);
            ret = -1;
        }
    }
#endif

pwrite_release:
    _lock_release(&fat_ctx->lock);
    return ret;
}

static int vfs_fat_fsync(void* ctx, int fd)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    FIL* file = &fat_ctx->files[fd];
    _lock_acquire(&fat_ctx->lock);
    FRESULT res = f_sync(file);
    _lock_release(&fat_ctx->lock);
    int rc = 0;
    if (res != FR_OK) {
        ESP_LOGD(TAG, "%s: fresult=%d", __func__, res);
        errno = fresult_to_errno(res);
        rc = -1;
    }
    return rc;
}

static int vfs_fat_close(void* ctx, int fd)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    _lock_acquire(&fat_ctx->lock);
    FIL* file = &fat_ctx->files[fd];

#ifdef CONFIG_FATFS_USE_FASTSEEK
    ff_memfree(file->cltbl);
    file->cltbl = NULL;
#endif

    FRESULT res = f_close(file);
    file_cleanup(fat_ctx, fd);
    _lock_release(&fat_ctx->lock);
    int rc = 0;
    if (res != FR_OK) {
        ESP_LOGD(TAG, "%s: fresult=%d", __func__, res);
        errno = fresult_to_errno(res);
        rc = -1;
    }
    return rc;
}

static off_t vfs_fat_lseek(void* ctx, int fd, off_t offset, int mode)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    FIL* file = &fat_ctx->files[fd];
    _lock_acquire(&fat_ctx->lock);
    off_t new_pos;
    if (mode == SEEK_SET) {
        new_pos = offset;
    } else if (mode == SEEK_CUR) {
        off_t cur_pos = f_tell(file);
        new_pos = cur_pos + offset;
    } else if (mode == SEEK_END) {
        off_t size = f_size(file);
        new_pos = size + offset;
    } else {
        errno = EINVAL;
        _lock_release(&fat_ctx->lock);
        return -1;
    }

#if FF_FS_EXFAT
    ESP_LOGD(TAG, "%s: offset=%ld, filesize:=%" PRIu64, __func__, new_pos, f_size(file));
#else
    ESP_LOGD(TAG, "%s: offset=%ld, filesize:=%" PRIu32, __func__, new_pos, f_size(file));
#endif
    FRESULT res = f_lseek(file, new_pos);
    if (res != FR_OK) {
        ESP_LOGD(TAG, "%s: fresult=%d", __func__, res);
        errno = fresult_to_errno(res);
        _lock_release(&fat_ctx->lock);
        return -1;
    }
    _lock_release(&fat_ctx->lock);
    return new_pos;
}

static int vfs_fat_fstat(void* ctx, int fd, struct stat * st)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    FIL* file = &fat_ctx->files[fd];
    _lock_acquire(&fat_ctx->lock);
    memset(st, 0, sizeof(*st));
    st->st_size = f_size(file);
    st->st_mode = S_IRWXU | S_IRWXG | S_IRWXO | S_IFREG;
    st->st_mtime = 0;
    st->st_atime = 0;
    st->st_ctime = 0;
    st->st_blksize = CONFIG_FATFS_VFS_FSTAT_BLKSIZE;
    _lock_release(&fat_ctx->lock);
    return 0;
}

static int vfs_fat_fcntl(void* ctx, int fd, int cmd, int arg)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    _lock_acquire(&fat_ctx->lock);
    int result;
    switch (cmd) {
        case F_GETFL:
            result = fat_ctx->flags[fd];
            break;
        case F_SETFL: {
            /* POSIX: F_SETFL changes status flags only; access mode is immutable.
             * FatFS honors O_APPEND on write(). O_NONBLOCK is stored for F_GETFL
             * round-trip but does not make I/O non-blocking. */
            const uint32_t setfl_mask = (uint32_t)(O_APPEND | O_NONBLOCK);
            fat_ctx->flags[fd] = (fat_ctx->flags[fd] & ~setfl_mask) | ((uint32_t)arg & setfl_mask);
            result = 0;
            break;
        }
#ifdef F_SETLK
        case F_SETLK:
#endif
#ifdef F_SETLKW
        case F_SETLKW:
#endif
#ifdef F_GETLK
        case F_GETLK:
#endif
#if defined(F_SETLK) || defined(F_SETLKW) || defined(F_GETLK)
            result = 0;
            break;
#endif
        default:
            errno = EINVAL;
            result = -1;
            break;
    }
    _lock_release(&fat_ctx->lock);
    return result;
}

#ifdef CONFIG_VFS_SUPPORT_DIR

static inline mode_t get_stat_mode(bool is_dir)
{
    return S_IRWXU | S_IRWXG | S_IRWXO |
            ((is_dir) ? S_IFDIR : S_IFREG);
}

static void update_stat_struct(struct stat *st, FILINFO *info)
{
    memset(st, 0, sizeof(*st));
    st->st_size = info->fsize;
    st->st_mode = get_stat_mode((info->fattrib & AM_DIR) != 0);
    fat_date_t fdate = { 0 };
    fdate.as_int = info->fdate;
    fat_time_t ftime = { 0 };
    ftime.as_int = info->ftime;
    struct tm tm = { 0 };
    tm.tm_mday = fdate.mday;
    tm.tm_mon = fdate.mon - 1;    /* unlike tm_mday, tm_mon is zero-based */
    tm.tm_year = fdate.year + 80;
    tm.tm_sec = ftime.sec * 2;
    tm.tm_min = ftime.min;
    tm.tm_hour = ftime.hour;
    /* FAT doesn't keep track if the time was DST or not, ask the C library
     * to try to figure this out. Note that this may yield incorrect result
     * in the hour before the DST comes in effect, when the local time can't
     * be converted to UTC uniquely.
     */
    tm.tm_isdst = -1;
    st->st_mtime = mktime(&tm);
    st->st_atime = 0;
    st->st_ctime = 0;
}

static vfs_fat_dir_t *vfs_fat_dir_alloc(const char *dir_path)
{
    const size_t dir_len = strlen(dir_path);
#if FF_USE_LFN
    const size_t buf_size = dir_len + 1 + FF_LFN_BUF + 2;
#else
    const size_t buf_size = dir_len + 1 + FF_SFN_BUF + 2;
#endif
    vfs_fat_dir_t *fat_dir = ff_memalloc(sizeof(vfs_fat_dir_t) + buf_size);
    if (fat_dir == NULL) {
        return NULL;
    }
    memset(fat_dir, 0, sizeof(*fat_dir));
    strcpy(fat_dir->path_buf, dir_path);
    fat_dir->dir_path = fat_dir->path_buf;
    fat_dir->cached_data.cached_file_path = fat_dir->path_buf + dir_len + 1;
    fat_dir->cached_data.cached_file_path_size = buf_size - (dir_len + 1);
    return fat_dir;
}

static void vfs_fat_clear_dir_stat_cache(vfs_fat_dir_t *fat_dir)
{
    memset(&fat_dir->cached_data.cached_fileinfo, 0, sizeof(fat_dir->cached_data.cached_fileinfo));
    if (fat_dir->cached_data.cached_file_path != NULL) {
        fat_dir->cached_data.cached_file_path[0] = '\0';
    }
}

static void vfs_fat_invalidate_stat_cache(vfs_fat_ctx_t *fat_ctx, const char *path)
{
    vfs_fat_dir_t *fat_dir;
    SLIST_FOREACH(fat_dir, &fat_ctx->open_dirs, open_dirs_entry) {
        if (fat_dir->cached_data.cached_file_path != NULL &&
                fat_dir->cached_data.cached_file_path[0] != '\0' &&
                strcmp(path, fat_dir->cached_data.cached_file_path) == 0) {
            vfs_fat_clear_dir_stat_cache(fat_dir);
        }
    }
}

static bool vfs_fat_consume_stat_cache(vfs_fat_ctx_t *fat_ctx, const char *path, struct stat *st)
{
    vfs_fat_dir_t *fat_dir;
    SLIST_FOREACH(fat_dir, &fat_ctx->open_dirs, open_dirs_entry) {
        if (fat_dir->cached_data.cached_file_path != NULL &&
                fat_dir->cached_data.cached_file_path[0] != '\0' &&
                strcmp(path, fat_dir->cached_data.cached_file_path) == 0) {
            update_stat_struct(st, &fat_dir->cached_data.cached_fileinfo);
            vfs_fat_clear_dir_stat_cache(fat_dir);
            return true;
        }
    }
    return false;
}

static void vfs_fat_cache_readdir_entry(vfs_fat_dir_t *fat_dir)
{
    vfs_fat_clear_dir_stat_cache(fat_dir);
    if (strcmp(fat_dir->dir_path, "/") == 0) {
        snprintf(fat_dir->cached_data.cached_file_path, fat_dir->cached_data.cached_file_path_size,
                 "/%s", fat_dir->filinfo.fname);
    } else {
        snprintf(fat_dir->cached_data.cached_file_path, fat_dir->cached_data.cached_file_path_size,
                 "%s/%s", fat_dir->dir_path, fat_dir->filinfo.fname);
    }
    fat_dir->cached_data.cached_fileinfo = fat_dir->filinfo;
}

static int vfs_fat_stat(void* ctx, const char * path, struct stat * st)
{
    if (strcmp(path, "/") == 0) {
        /* FatFS f_stat function does not work for the drive root.
         * Just pretend that this is a directory.
         */
        memset(st, 0, sizeof(*st));
        st->st_mode = get_stat_mode(true);
        return 0;
    }

    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;

    _lock_acquire(&fat_ctx->lock);
    if (vfs_fat_consume_stat_cache(fat_ctx, path, st)) {
        _lock_release(&fat_ctx->lock);
        return 0;
    }

    prepend_drive_to_path(fat_ctx, &path, NULL);
    FILINFO info;
    FRESULT res = f_stat(path, &info);
    _lock_release(&fat_ctx->lock);
    if (res != FR_OK) {
        ESP_LOGD(TAG, "%s: fresult=%d", __func__, res);
        errno = fresult_to_errno(res);
        return -1;
    }

    update_stat_struct(st, &info);
    return 0;
}

static int vfs_fat_unlink(void* ctx, const char *path)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    _lock_acquire(&fat_ctx->lock);
    vfs_fat_invalidate_stat_cache(fat_ctx, path);
    prepend_drive_to_path(fat_ctx, &path, NULL);
    FRESULT res = f_unlink(path);
    _lock_release(&fat_ctx->lock);
    if (res != FR_OK) {
        ESP_LOGD(TAG, "%s: fresult=%d", __func__, res);
        errno = fresult_to_errno(res);
        return -1;
    }
    return 0;
}

static int vfs_fat_link(void* ctx, const char* n1, const char* n2)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    _lock_acquire(&fat_ctx->lock);
    prepend_drive_to_path(fat_ctx, &n1, &n2);

    FRESULT res = FR_OK;
    int ret = 0;

    FIL* pf1 = (FIL*) ff_memalloc(sizeof(FIL));
    FIL* pf2 = (FIL*) ff_memalloc(sizeof(FIL));

    const size_t copy_buf_size = fat_ctx->fs.csize;
    void* buf = ff_memalloc(copy_buf_size);
    if (buf == NULL || pf1 == NULL || pf2 == NULL) {
        ESP_LOGD(TAG, "alloc failed, pf1=%p, pf2=%p, buf=%p", pf1, pf2, buf);
        _lock_release(&fat_ctx->lock);
        errno = ENOMEM;
        ret = -1;
        goto cleanup;
    }

    memset(pf1, 0, sizeof(*pf1));
    memset(pf2, 0, sizeof(*pf2));
    if (!fil_prepare(pf1) || !fil_prepare(pf2)) {
        _lock_release(&fat_ctx->lock);
        errno = ENOMEM;
        ret = -1;
        goto cleanup;
    }

    res = f_open(pf1, n1, FA_READ | FA_OPEN_EXISTING);
    if (res != FR_OK) {
        _lock_release(&fat_ctx->lock);
        goto cleanup;
    }

    res = f_open(pf2, n2, FA_WRITE | FA_CREATE_NEW);

#if !CONFIG_FATFS_LINK_LOCK
    _lock_release(&fat_ctx->lock);
#endif

    if (res != FR_OK) {
        goto close_old;
    }

    size_t size_left = f_size(pf1);
    while (size_left > 0) {
        UINT will_copy = (size_left < copy_buf_size) ? size_left : copy_buf_size;
        UINT read = 0;
        res = f_read(pf1, buf, will_copy, &read);
        if (res != FR_OK) {
            goto close_both;
        } else if (read != will_copy) {
            res = FR_DISK_ERR;
            goto close_both;
        }
        UINT written = 0;
        res = f_write(pf2, buf, will_copy, &written);
        if (res != FR_OK) {
            goto close_both;
        } else if (written != will_copy) {
            res = FR_DISK_ERR;
            goto close_both;
        }
        size_left -= will_copy;
    }

close_both:
    f_close(pf2);

close_old:
    f_close(pf1);

#if CONFIG_FATFS_LINK_LOCK
    _lock_release(&fat_ctx->lock);
#endif

cleanup:
    free(buf);
    fil_release(pf2);
    fil_release(pf1);
    if (ret == 0 && res != FR_OK) {
        ESP_LOGD(TAG, "%s: fresult=%d", __func__, res);
        errno = fresult_to_errno(res);
        return -1;
    }

    return ret;
}

static int vfs_fat_rename(void* ctx, const char *src, const char *dst)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    _lock_acquire(&fat_ctx->lock);
    vfs_fat_invalidate_stat_cache(fat_ctx, src);
    vfs_fat_invalidate_stat_cache(fat_ctx, dst);
    prepend_drive_to_path(fat_ctx, &src, &dst);
    FRESULT res = f_rename(src, dst);
    _lock_release(&fat_ctx->lock);
    if (res != FR_OK) {
        ESP_LOGD(TAG, "%s: fresult=%d", __func__, res);
        errno = fresult_to_errno(res);
        return -1;
    }
    return 0;
}

static DIR* vfs_fat_opendir(void* ctx, const char* name)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;

    _lock_acquire(&fat_ctx->lock);
    vfs_fat_dir_t* fat_dir = vfs_fat_dir_alloc(name);
    if (!fat_dir) {
        _lock_release(&fat_ctx->lock);
        errno = ENOMEM;
        return NULL;
    }

    prepend_drive_to_path(fat_ctx, &name, NULL);
    FRESULT res = f_opendir(&fat_dir->ffdir, name);
    if (res != FR_OK) {
        _lock_release(&fat_ctx->lock);
        free(fat_dir);
        ESP_LOGD(TAG, "%s: fresult=%d", __func__, res);
        errno = fresult_to_errno(res);
        return NULL;
    }

    SLIST_INSERT_HEAD(&fat_ctx->open_dirs, fat_dir, open_dirs_entry);
    _lock_release(&fat_ctx->lock);
    return (DIR*) fat_dir;
}

static int vfs_fat_closedir(void* ctx, DIR* pdir)
{
    assert(pdir);
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    vfs_fat_dir_t* fat_dir = (vfs_fat_dir_t*) pdir;

    _lock_acquire(&fat_ctx->lock);
    SLIST_REMOVE(&fat_ctx->open_dirs, fat_dir, vfs_fat_dir_t, open_dirs_entry);
    vfs_fat_clear_dir_stat_cache(fat_dir);
    _lock_release(&fat_ctx->lock);

    FRESULT res = f_closedir(&fat_dir->ffdir);
    free(pdir);
    if (res != FR_OK) {
        ESP_LOGD(TAG, "%s: fresult=%d", __func__, res);
        errno = fresult_to_errno(res);
        return -1;
    }
    return 0;
}

static struct dirent* vfs_fat_readdir(void* ctx, DIR* pdir)
{
    assert(ctx);
    assert(pdir);
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    vfs_fat_dir_t* fat_dir = (vfs_fat_dir_t*) pdir;
    struct dirent* out_dirent;
    int err = vfs_fat_readdir_r(ctx, pdir, &fat_dir->cur_dirent, &out_dirent);
    if (err != 0) {
        errno = err;
        return NULL;
    }
    if (out_dirent == NULL) {
        return NULL;
    }

    /* Cache FILINFO per directory stream so a following stat() on the same path
     * can reuse data already obtained by readdir (see GH #10220). */
    _lock_acquire(&fat_ctx->lock);
    vfs_fat_cache_readdir_entry(fat_dir);
    _lock_release(&fat_ctx->lock);
    return out_dirent;
}

static int vfs_fat_readdir_r(void* ctx, DIR* pdir,
        struct dirent* entry, struct dirent** out_dirent)
{
    assert(pdir);
    vfs_fat_dir_t* fat_dir = (vfs_fat_dir_t*) pdir;
    FRESULT res = f_readdir(&fat_dir->ffdir, &fat_dir->filinfo);
    if (res != FR_OK) {
        *out_dirent = NULL;
        ESP_LOGD(TAG, "%s: fresult=%d", __func__, res);
        return fresult_to_errno(res);
    }
    if (fat_dir->filinfo.fname[0] == 0) {
        // end of directory
        *out_dirent = NULL;
        return 0;
    }
    entry->d_ino = 0;
    if (fat_dir->filinfo.fattrib & AM_DIR) {
        entry->d_type = DT_DIR;
    } else {
        entry->d_type = DT_REG;
    }
    strlcpy(entry->d_name, fat_dir->filinfo.fname,
            sizeof(entry->d_name));
    fat_dir->offset++;
    *out_dirent = entry;
    return 0;
}

static long vfs_fat_telldir(void* ctx, DIR* pdir)
{
    assert(pdir);
    vfs_fat_dir_t* fat_dir = (vfs_fat_dir_t*) pdir;
    return fat_dir->offset;
}

static void vfs_fat_seekdir(void* ctx, DIR* pdir, long offset)
{
    assert(pdir);
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    vfs_fat_dir_t* fat_dir = (vfs_fat_dir_t*) pdir;
    FRESULT res;
    _lock_acquire(&fat_ctx->lock);
    if (offset < fat_dir->offset) {
        res = f_rewinddir(&fat_dir->ffdir);
        if (res != FR_OK) {
            ESP_LOGD(TAG, "%s: rewinddir fresult=%d", __func__, res);
            errno = fresult_to_errno(res);
            goto seekdir_done;
        }
        fat_dir->offset = 0;
    }
    while (fat_dir->offset < offset) {
        res = f_readdir(&fat_dir->ffdir, &fat_dir->filinfo);
        if (res != FR_OK) {
            ESP_LOGD(TAG, "%s: f_readdir fresult=%d", __func__, res);
            errno = fresult_to_errno(res);
            goto seekdir_done;
        }
        fat_dir->offset++;
    }
seekdir_done:
    _lock_release(&fat_ctx->lock);
}

static int vfs_fat_mkdir(void* ctx, const char* name, mode_t mode)
{
    (void) mode;
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    _lock_acquire(&fat_ctx->lock);
    prepend_drive_to_path(fat_ctx, &name, NULL);
    FRESULT res = f_mkdir(name);
    _lock_release(&fat_ctx->lock);
    if (res != FR_OK) {
        ESP_LOGD(TAG, "%s: fresult=%d", __func__, res);
        errno = fresult_to_errno(res);
        return -1;
    }
    return 0;
}

static int vfs_fat_rmdir(void* ctx, const char* name)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    _lock_acquire(&fat_ctx->lock);
    prepend_drive_to_path(fat_ctx, &name, NULL);
    FRESULT res = f_unlink(name);
    _lock_release(&fat_ctx->lock);
    if (res != FR_OK) {
        ESP_LOGD(TAG, "%s: fresult=%d", __func__, res);
        errno = fresult_to_errno(res);
        return -1;
    }
    return 0;
}

static int vfs_fat_access(void* ctx, const char *path, int amode)
{
    FILINFO info;
    int ret = 0;
    FRESULT res;

    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;

    _lock_acquire(&fat_ctx->lock);
    prepend_drive_to_path(fat_ctx, &path, NULL);
    res = f_stat(path, &info);
    _lock_release(&fat_ctx->lock);

    if (res == FR_OK) {
        if (((amode & W_OK) == W_OK) && ((info.fattrib & AM_RDO) == AM_RDO)) {
            ret = -1;
            errno = EACCES;
        }
        // There is no flag to test readable or executable: we assume that if
        // it exists then it is readable and executable
    } else {
        ret = -1;
        errno = fresult_to_errno(res);
    }

    return ret;
}

static FRESULT f_write_zero_mem(FIL* fp, FSIZE_t data_size, FSIZE_t buf_size, UINT* bytes_written)
{
    if (fp == NULL || data_size <= 0 || buf_size <= 0) {
        return FR_INVALID_PARAMETER;
    }

    void* buf = ff_memalloc(buf_size);
    if (buf == NULL) {
        return FR_DISK_ERR;
    }
    memset(buf, 0, buf_size);

    FRESULT res = FR_OK;
    UINT bw = 0;
    FSIZE_t i = 0;
    if (bytes_written != NULL) {
        *bytes_written = 0;
    }

    if (data_size > buf_size) { // prevent unsigned underflow
        for (; i < (data_size - buf_size); i += buf_size) { // write chunks of buf_size
            res = f_write(fp, buf, (UINT) buf_size, &bw);
            if (res != FR_OK) {
                goto out;
            }
            if (bytes_written != NULL) {
                *bytes_written += bw;
            }
        }
    }

    if (i < data_size) { // write the remaining data
        res = f_write(fp, buf, (UINT) (data_size - i), &bw);
        if (res == FR_OK && bytes_written != NULL) {
            *bytes_written += bw;
        }
    }

out:
    ff_memfree(buf);
    return res;
}

static int vfs_fat_truncate(void* ctx, const char *path, off_t length)
{
    FRESULT res;
    FIL* file = NULL;

    int ret = 0;

    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;

    if (length < 0) {
        errno = EINVAL;
        ret = -1;
        goto out;
    }

    _lock_acquire(&fat_ctx->lock);
    vfs_fat_invalidate_stat_cache(fat_ctx, path);
    prepend_drive_to_path(fat_ctx, &path, NULL);

    file = (FIL*) ff_memalloc(sizeof(FIL));
    if (file == NULL) {
        _lock_release(&fat_ctx->lock);
        ESP_LOGD(TAG, "truncate alloc failed");
        errno = ENOMEM;
        ret = -1;
        goto out;
    }
    memset(file, 0, sizeof(*file));
    if (!fil_prepare(file)) {
        _lock_release(&fat_ctx->lock);
        errno = ENOMEM;
        ret = -1;
        goto out;
    }

    res = f_open(file, path, FA_WRITE);

    if (res != FR_OK) {
        _lock_release(&fat_ctx->lock);
        ESP_LOGD(TAG, "%s: fresult=%d", __func__, res);
        errno = fresult_to_errno(res);
        ret = -1;
        goto out;
    }

    FSIZE_t seek_ptr_pos = (FSIZE_t) f_tell(file); // current seek pointer position
    FSIZE_t sz = (FSIZE_t) f_size(file); // current file size (end of file position)

    res = f_lseek(file, length);
    if (res != FR_OK || f_tell(file) != length) {
        goto lseek_or_write_fail;
    }

    if (sz < length) {
        res = f_lseek(file, sz); // go to the previous end of file
        if (res != FR_OK) {
            goto lseek_or_write_fail;
        }

        FSIZE_t new_free_space = ((FSIZE_t) length) - sz;
        UINT written;

        if (new_free_space > UINT32_MAX) {
            _lock_release(&fat_ctx->lock);
            ESP_LOGE(TAG, "%s: Cannot extend the file more than 4GB at once", __func__);
            ret = -1;
            goto close;
        }

        FSIZE_t buf_size_limit = F_WRITE_MALLOC_ZEROING_BUF_SIZE_LIMIT;
        FSIZE_t buf_size = new_free_space < buf_size_limit ? new_free_space : buf_size_limit;
        res = f_write_zero_mem(file, new_free_space, buf_size, &written);

        if (res != FR_OK) {
            goto lseek_or_write_fail;
        } else if (written != (UINT) new_free_space) {
            res = FR_DISK_ERR;
            goto lseek_or_write_fail;
        }

        res = f_lseek(file, seek_ptr_pos); // return to the original position
        if (res != FR_OK) {
            goto lseek_or_write_fail;
        }
    } else {
        res = f_truncate(file);

        if (res != FR_OK) {
            _lock_release(&fat_ctx->lock);
            ESP_LOGD(TAG, "%s: fresult=%d", __func__, res);
            errno = fresult_to_errno(res);
            ret = -1;
            goto close;
        }
    }

#if CONFIG_FATFS_IMMEDIATE_FSYNC
    res = f_sync(file);
    if (res != FR_OK) {
        ESP_LOGD(TAG, "%s: fresult=%d", __func__, res);
        errno = fresult_to_errno(res);
        ret = -1;
    }
#endif

    _lock_release(&fat_ctx->lock);

close:
    res = f_close(file);

    if (res != FR_OK) {
        ESP_LOGE(TAG, "closing file opened for truncate failed");
        // Overwrite previous errors, since not being able to close
        // an opened file is a more critical issue.
        errno = fresult_to_errno(res);
        ret = -1;
    }

out:
    fil_release(file);
    return ret;

lseek_or_write_fail:
    _lock_release(&fat_ctx->lock);
    ESP_LOGD(TAG, "%s: fresult=%d", __func__, res);
    errno = fresult_to_errno(res);
    ret = -1;
    goto close;
}

static int vfs_fat_ftruncate(void* ctx, int fd, off_t length)
{
    FRESULT res;
    FIL* file = NULL;

    int ret = 0;

    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;

    if (length < 0) {
        errno = EINVAL;
        ret = -1;
        return ret;
    }

    _lock_acquire(&fat_ctx->lock);
    file = &fat_ctx->files[fd];
    if (file == NULL) {
        ESP_LOGD(TAG, "ftruncate NULL file pointer");
        errno = EINVAL;
        ret = -1;
        goto out;
    }

    FSIZE_t seek_ptr_pos = (FSIZE_t) f_tell(file); // current seek pointer position
    FSIZE_t sz = (FSIZE_t) f_size(file); // current file size (end of file position)

    res = f_lseek(file, length);
    if (res != FR_OK || f_tell(file) != length) {
        goto fail;
    }

    if (sz < length) {
        res = f_lseek(file, sz); // go to the previous end of file
        if (res != FR_OK) {
            goto fail;
        }

        FSIZE_t new_free_space = ((FSIZE_t) length) - sz;
        UINT written;

        if (new_free_space > UINT32_MAX) {
            ESP_LOGE(TAG, "%s: Cannot extend the file more than 4GB at once", __func__);
            ret = -1;
            goto out;
        }

        FSIZE_t buf_size_limit = F_WRITE_MALLOC_ZEROING_BUF_SIZE_LIMIT;
        FSIZE_t buf_size = new_free_space < buf_size_limit ? new_free_space : buf_size_limit;
        res = f_write_zero_mem(file, new_free_space, buf_size, &written);

        if (res != FR_OK) {
            goto fail;
        } else if (written != (UINT) new_free_space) {
            res = FR_DISK_ERR;
            goto fail;
        }

        res = f_lseek(file, seek_ptr_pos); // return to the original position
        if (res != FR_OK) {
            goto fail;
        }
    } else {
        res = f_truncate(file);

        if (res != FR_OK) {
            goto fail;
        }
    }

#if CONFIG_FATFS_IMMEDIATE_FSYNC
    res = f_sync(file);
    if (res != FR_OK) {
        ESP_LOGD(TAG, "%s: fresult=%d", __func__, res);
        errno = fresult_to_errno(res);
        ret = -1;
    }
#endif

out:
    _lock_release(&fat_ctx->lock);
    return ret;

fail:
    ESP_LOGD(TAG, "%s: fresult=%d", __func__, res);
    errno = fresult_to_errno(res);
    ret = -1;
    goto out;
}

static int vfs_fat_utime(void *ctx, const char *path, const struct utimbuf *times)
{
    FILINFO filinfo_time;

    {
        struct tm tm_time = { 0 };

        if (times) {
            localtime_r(&times->modtime, &tm_time);
        } else {
            // use current time
            struct timeval tv;
            gettimeofday(&tv, NULL);
            localtime_r(&tv.tv_sec, &tm_time);
        }

        if (tm_time.tm_year < 80) {
            // FATFS cannot handle years before 1980
            errno = EINVAL;
            return -1;
        }

        fat_date_t fdate;
        fat_time_t ftime;

        // this time transformation is essentially the reverse of the one in vfs_fat_stat()
        fdate.mday = tm_time.tm_mday;
        fdate.mon = tm_time.tm_mon + 1;     // January in fdate.mon is 1, and 0 in tm_time.tm_mon
        fdate.year = tm_time.tm_year - 80;  // tm_time.tm_year=0 is 1900, tm_time.tm_year=0 is 1980
        ftime.sec = tm_time.tm_sec / 2;     // ftime.sec counts seconds by 2
        ftime.min = tm_time.tm_min;
        ftime.hour = tm_time.tm_hour;

        filinfo_time.fdate = fdate.as_int;
        filinfo_time.ftime = ftime.as_int;
    }

    vfs_fat_ctx_t *fat_ctx = (vfs_fat_ctx_t *) ctx;
    _lock_acquire(&fat_ctx->lock);
    prepend_drive_to_path(fat_ctx, &path, NULL);
    FRESULT res = f_utime(path, &filinfo_time);
    _lock_release(&fat_ctx->lock);

    if (res != FR_OK) {
        ESP_LOGD(TAG, "%s: fresult=%d", __func__, res);
        errno = fresult_to_errno(res);
        return -1;
    }

    return 0;
}

#endif // CONFIG_VFS_SUPPORT_DIR


/* <=== VFS API end */


/* Journaled wrappers for VFS API calls, exposed
 * Follows the structure of the "native" VFS configuration (Kconfig defines like CONFIG_VFS_SUPPORT_DIR, etc)
 * esp_fs_journaling config uses VFS setup as the default, but still allows own modifications
 */

static esp_jrnl_handle_t s_jrnl_handles[JRNL_MAX_HANDLES] = {[0 ... JRNL_MAX_HANDLES - 1] = JRNL_INVALID_HANDLE};

#define ESP_JRNL_CHECK_ERRNO(oper, erno, retval) \
    if (oper != ESP_OK) { \
        errno = erno; \
        return retval; \
    }

static int vfs_fat_open_jrnl(void* ctx, const char * path, int flags, int mode)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    esp_jrnl_handle_t jrnl_handle = s_jrnl_handles[fat_ctx->fs.pdrv];

    ESP_LOGV(TAG, "vfs_fat_open_jrnl (path: %s, flags: %d, mode: %d, pdrv: %d, jrnl_handle: %ld", path, flags, mode, fat_ctx->fs.pdrv, jrnl_handle);

    ESP_JRNL_CHECK_ERRNO(esp_jrnl_start(jrnl_handle), EBADF, -1);
    int fd = vfs_fat_open(ctx, path, flags, mode);
    ESP_JRNL_CHECK_ERRNO(esp_jrnl_stop(jrnl_handle, fd >= 0), EBADF, -1);

    return fd;
}

static ssize_t vfs_fat_write_jrnl(void* ctx, int fd, const void * data, size_t size)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    esp_jrnl_handle_t jrnl_handle = s_jrnl_handles[fat_ctx->fs.pdrv];

    ESP_JRNL_CHECK_ERRNO(esp_jrnl_start(jrnl_handle), EBADF, -1);
    ssize_t written = vfs_fat_write(ctx, fd, data, size);
    ESP_JRNL_CHECK_ERRNO(esp_jrnl_stop(jrnl_handle, written >= 0), EBADF, -1);

    return written;
}

/* FatFS tiny mode can flush a dirty window during reads. Journal reads unconditionally
 * because FF_FS_TINY is always defined (0 or 1); wrapping a non-tiny read is cheap.
 */
static ssize_t vfs_fat_read_jrnl(void* ctx, int fd, void * dst, size_t size)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    esp_jrnl_handle_t jrnl_handle = s_jrnl_handles[fat_ctx->fs.pdrv];

    ESP_JRNL_CHECK_ERRNO(esp_jrnl_start(jrnl_handle), EBADF, -1);
    ssize_t read = vfs_fat_read(ctx, fd, dst, size);
    ESP_JRNL_CHECK_ERRNO(esp_jrnl_stop(jrnl_handle, read >= 0), EBADF, -1);

    return read;
}

static ssize_t vfs_fat_pread_jrnl(void *ctx, int fd, void *dst, size_t size, off_t offset)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    esp_jrnl_handle_t jrnl_handle = s_jrnl_handles[fat_ctx->fs.pdrv];

    ESP_JRNL_CHECK_ERRNO(esp_jrnl_start(jrnl_handle), EBADF, -1);
    ssize_t read = vfs_fat_pread(ctx, fd, dst, size, offset);
    ESP_JRNL_CHECK_ERRNO(esp_jrnl_stop(jrnl_handle, read >= 0), EBADF, -1);

    return read;
}

static ssize_t vfs_fat_pwrite_jrnl(void *ctx, int fd, const void *src, size_t size, off_t offset)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    esp_jrnl_handle_t jrnl_handle = s_jrnl_handles[fat_ctx->fs.pdrv];

    ESP_JRNL_CHECK_ERRNO(esp_jrnl_start(jrnl_handle), EBADF, -1);
    ssize_t written = vfs_fat_pwrite(ctx, fd, src, size, offset);
    ESP_JRNL_CHECK_ERRNO(esp_jrnl_stop(jrnl_handle, written >= 0), EBADF, -1);

    return written;
}

static ssize_t vfs_fat_fsync_jrnl(void* ctx, int fd)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    esp_jrnl_handle_t jrnl_handle = s_jrnl_handles[fat_ctx->fs.pdrv];

    ESP_JRNL_CHECK_ERRNO(esp_jrnl_start(jrnl_handle), EBADF, -1);
    int res = vfs_fat_fsync(ctx, fd);
    ESP_JRNL_CHECK_ERRNO(esp_jrnl_stop(jrnl_handle, res == 0), EBADF, -1);

    return res;
}

static int vfs_fat_close_jrnl(void* ctx, int fd)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    esp_jrnl_handle_t jrnl_handle = s_jrnl_handles[fat_ctx->fs.pdrv];

    ESP_JRNL_CHECK_ERRNO(esp_jrnl_start(jrnl_handle), EBADF, -1);
    int rc = vfs_fat_close(ctx, fd);
    ESP_JRNL_CHECK_ERRNO(esp_jrnl_stop(jrnl_handle, rc >= 0), EBADF, -1);

    return rc;
}

static off_t vfs_fat_lseek_jrnl(void* ctx, int fd, off_t offset, int mode)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    esp_jrnl_handle_t jrnl_handle = s_jrnl_handles[fat_ctx->fs.pdrv];

    ESP_JRNL_CHECK_ERRNO(esp_jrnl_start(jrnl_handle), EBADF, -1);
    off_t new_pos = vfs_fat_lseek(ctx, fd, offset, mode);
    ESP_JRNL_CHECK_ERRNO(esp_jrnl_stop(jrnl_handle, new_pos >= 0), EBADF, -1);

    return new_pos;
}

#ifdef CONFIG_VFS_SUPPORT_DIR
static int vfs_fat_unlink_jrnl(void* ctx, const char *path)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    esp_jrnl_handle_t jrnl_handle = s_jrnl_handles[fat_ctx->fs.pdrv];

    ESP_JRNL_CHECK_ERRNO(esp_jrnl_start(jrnl_handle), EBADF, -1);
    int res = vfs_fat_unlink(ctx, path);
    ESP_JRNL_CHECK_ERRNO(esp_jrnl_stop(jrnl_handle, res == 0), EBADF, -1);

    return res;
}

static int vfs_fat_link_jrnl(void* ctx, const char* n1, const char* n2)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    esp_jrnl_handle_t jrnl_handle = s_jrnl_handles[fat_ctx->fs.pdrv];

    ESP_JRNL_CHECK_ERRNO(esp_jrnl_start(jrnl_handle), EBADF, -1);
    int res = vfs_fat_link(ctx, n1, n2);
    ESP_JRNL_CHECK_ERRNO(esp_jrnl_stop(jrnl_handle, res == 0), EBADF, -1);

    return res;
}

static int vfs_fat_rename_jrnl(void* ctx, const char *src, const char *dst)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    esp_jrnl_handle_t jrnl_handle = s_jrnl_handles[fat_ctx->fs.pdrv];

    ESP_JRNL_CHECK_ERRNO(esp_jrnl_start(jrnl_handle), EBADF, -1);
    int res = vfs_fat_rename(ctx, src, dst);
    ESP_JRNL_CHECK_ERRNO(esp_jrnl_stop(jrnl_handle, res == 0), EBADF, -1);

    return res;
}

static struct dirent* vfs_fat_readdir_jrnl(void* ctx, DIR* pdir)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    esp_jrnl_handle_t jrnl_handle = s_jrnl_handles[fat_ctx->fs.pdrv];

    if (esp_jrnl_start(jrnl_handle) != ESP_OK) {
        errno = EBADF;
        return NULL;
    }

    /* End of directory is a NULL result with errno left at 0. Canceling that read
     * discards the transaction that made the directory entry visible. */
    errno = 0;
    struct dirent* out_dirent = vfs_fat_readdir(ctx, pdir);
    const bool read_ok = (out_dirent != NULL) || (errno == 0);

    if (esp_jrnl_stop(jrnl_handle, read_ok) != ESP_OK) {
        /* out_dirent points into the heap-allocated vfs_fat_dir_t
         * (its cur_dirent member), it is NOT a separately malloc'd block - must not be free()d */
        out_dirent = NULL;
        errno = EBADF;
    }

    return out_dirent;
}

static void vfs_fat_seekdir_jrnl(void* ctx, DIR* pdir, long offset)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    esp_jrnl_handle_t jrnl_handle = s_jrnl_handles[fat_ctx->fs.pdrv];

    if (esp_jrnl_start(jrnl_handle) != ESP_OK) {
        errno = EBADF;
        return;
    }

    vfs_fat_seekdir(ctx, pdir, offset);

    if (esp_jrnl_stop(jrnl_handle, true) != ESP_OK) {
        errno = EBADF;
    }
}

static int vfs_fat_mkdir_jrnl(void* ctx, const char* name, mode_t mode)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    esp_jrnl_handle_t jrnl_handle = s_jrnl_handles[fat_ctx->fs.pdrv];

    ESP_JRNL_CHECK_ERRNO(esp_jrnl_start(jrnl_handle), EBADF, -1);
    int res = vfs_fat_mkdir(ctx, name, mode);
    ESP_JRNL_CHECK_ERRNO(esp_jrnl_stop(jrnl_handle, res == 0), EBADF, -1);

    return res;
}

static int vfs_fat_rmdir_jrnl(void* ctx, const char* name)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    esp_jrnl_handle_t jrnl_handle = s_jrnl_handles[fat_ctx->fs.pdrv];

    ESP_JRNL_CHECK_ERRNO(esp_jrnl_start(jrnl_handle), EBADF, -1);
    int res = vfs_fat_rmdir(ctx, name);
    ESP_JRNL_CHECK_ERRNO(esp_jrnl_stop(jrnl_handle, res == 0), EBADF, -1);

    return res;
}

static int vfs_fat_truncate_jrnl(void* ctx, const char *path, off_t length)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    esp_jrnl_handle_t jrnl_handle = s_jrnl_handles[fat_ctx->fs.pdrv];

    ESP_JRNL_CHECK_ERRNO(esp_jrnl_start(jrnl_handle), EBADF, -1);
    int res = vfs_fat_truncate(ctx, path, length);
    ESP_JRNL_CHECK_ERRNO(esp_jrnl_stop(jrnl_handle, res == 0), EBADF, -1);

    return res;
}

static int vfs_fat_ftruncate_jrnl(void* ctx, int fd, off_t length)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    esp_jrnl_handle_t jrnl_handle = s_jrnl_handles[fat_ctx->fs.pdrv];

    ESP_JRNL_CHECK_ERRNO(esp_jrnl_start(jrnl_handle), EBADF, -1);
    int res = vfs_fat_ftruncate(ctx, fd, length);
    ESP_JRNL_CHECK_ERRNO(esp_jrnl_stop(jrnl_handle, res == 0), EBADF, -1);

    return res;
}

static int vfs_fat_utime_jrnl(void *ctx, const char *path, const struct utimbuf *times)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    esp_jrnl_handle_t jrnl_handle = s_jrnl_handles[fat_ctx->fs.pdrv];

    ESP_JRNL_CHECK_ERRNO(esp_jrnl_start(jrnl_handle), EBADF, -1);
    int res = vfs_fat_utime(ctx, path, times);
    ESP_JRNL_CHECK_ERRNO(esp_jrnl_stop(jrnl_handle, res == 0), EBADF, -1);

    return res;
}

/* Metadata reads can trigger FatFS sync_window() when loading another sector.
 * Commit on logical errors (e.g. ENOENT/EACCES) so flushed windows are not lost. */
static int vfs_fat_stat_jrnl(void* ctx, const char * path, struct stat * st)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    esp_jrnl_handle_t jrnl_handle = s_jrnl_handles[fat_ctx->fs.pdrv];

    ESP_JRNL_CHECK_ERRNO(esp_jrnl_start(jrnl_handle), EBADF, -1);
    int res = vfs_fat_stat(ctx, path, st);
    const bool commit = (res == 0) || (errno != EIO);
    ESP_JRNL_CHECK_ERRNO(esp_jrnl_stop(jrnl_handle, commit), EBADF, -1);

    return res;
}

static int vfs_fat_access_jrnl(void* ctx, const char *path, int amode)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    esp_jrnl_handle_t jrnl_handle = s_jrnl_handles[fat_ctx->fs.pdrv];

    ESP_JRNL_CHECK_ERRNO(esp_jrnl_start(jrnl_handle), EBADF, -1);
    int res = vfs_fat_access(ctx, path, amode);
    const bool commit = (res == 0) || (errno != EIO);
    ESP_JRNL_CHECK_ERRNO(esp_jrnl_stop(jrnl_handle, commit), EBADF, -1);

    return res;
}

static DIR* vfs_fat_opendir_jrnl(void* ctx, const char* name)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    esp_jrnl_handle_t jrnl_handle = s_jrnl_handles[fat_ctx->fs.pdrv];

    if (esp_jrnl_start(jrnl_handle) != ESP_OK) {
        errno = EBADF;
        return NULL;
    }
    DIR* dir = vfs_fat_opendir(ctx, name);
    const bool commit = (dir != NULL) || (errno != EIO);
    if (esp_jrnl_stop(jrnl_handle, commit) != ESP_OK) {
        if (dir != NULL) {
            vfs_fat_closedir(ctx, dir);
        }
        errno = EBADF;
        return NULL;
    }
    return dir;
}

static int vfs_fat_readdir_r_jrnl(void* ctx, DIR* pdir,
                                  struct dirent* entry, struct dirent** out_dirent)
{
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ctx;
    esp_jrnl_handle_t jrnl_handle = s_jrnl_handles[fat_ctx->fs.pdrv];

    if (esp_jrnl_start(jrnl_handle) != ESP_OK) {
        if (out_dirent != NULL) {
            *out_dirent = NULL;
        }
        return EBADF;
    }
    int err = vfs_fat_readdir_r(ctx, pdir, entry, out_dirent);
    const bool commit = (err != EIO);
    if (esp_jrnl_stop(jrnl_handle, commit) != ESP_OK) {
        if (out_dirent != NULL) {
            *out_dirent = NULL;
        }
        return EBADF;
    }
    return err;
}
#endif //CONFIG_VFS_SUPPORT_DIR


/* internal helpers */

static esp_err_t vfs_fat_get_default_api(esp_vfs_t *vfs)
{
    if (vfs == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    memset(vfs, 0, sizeof(*vfs));
    vfs->flags = ESP_VFS_FLAG_CONTEXT_PTR;
    vfs->write_p = &vfs_fat_write_jrnl;
    vfs->lseek_p = &vfs_fat_lseek_jrnl;
    vfs->read_p = &vfs_fat_read_jrnl;
    vfs->pread_p = &vfs_fat_pread_jrnl;
    vfs->pwrite_p = &vfs_fat_pwrite_jrnl;
    vfs->open_p = &vfs_fat_open_jrnl;
    vfs->close_p = &vfs_fat_close_jrnl;
    vfs->fstat_p = &vfs_fat_fstat; /* reads in-memory FIL only; never touches disk */
    vfs->fcntl_p = &vfs_fat_fcntl;
    vfs->fsync_p = &vfs_fat_fsync_jrnl;
#ifdef CONFIG_VFS_SUPPORT_DIR
    vfs->stat_p = &vfs_fat_stat_jrnl;
    vfs->link_p = &vfs_fat_link_jrnl;
    vfs->unlink_p = &vfs_fat_unlink_jrnl;
    vfs->rename_p = &vfs_fat_rename_jrnl;
    vfs->opendir_p = &vfs_fat_opendir_jrnl;
    vfs->closedir_p = &vfs_fat_closedir;
    vfs->readdir_p = &vfs_fat_readdir_jrnl;
    vfs->readdir_r_p = &vfs_fat_readdir_r_jrnl;
    vfs->seekdir_p = &vfs_fat_seekdir_jrnl;
    vfs->telldir_p = &vfs_fat_telldir;
    vfs->mkdir_p = &vfs_fat_mkdir_jrnl;
    vfs->rmdir_p = &vfs_fat_rmdir_jrnl;
    vfs->access_p = &vfs_fat_access_jrnl;
    vfs->truncate_p = &vfs_fat_truncate_jrnl;
    vfs->ftruncate_p = &vfs_fat_ftruncate_jrnl;
    vfs->utime_p = &vfs_fat_utime_jrnl;
#endif // CONFIG_VFS_SUPPORT_DIR

    return ESP_OK;
}

static void vfs_fat_free_dyn_buffers(vfs_fat_ctx_t *fat_ctx)
{
#if FF_USE_DYN_BUFFER
#if !FF_FS_TINY
    for (size_t i = 0; i < fat_ctx->max_files; ++i) {
        ff_memfree(fat_ctx->files[i].buf);
        fat_ctx->files[i].buf = NULL;
    }
#endif
    ff_memfree(fat_ctx->heap_win);
    fat_ctx->heap_win = NULL;
    fat_ctx->fs.win = NULL;
#else
    (void) fat_ctx;
#endif
#if FF_USE_LFN == 3
    ff_memfree(fat_ctx->heap_lfn);
    fat_ctx->heap_lfn = NULL;
    fat_ctx->fs.lfnwork = NULL;
#endif
}

esp_err_t vfs_fat_register_cfg_jrnl(const esp_vfs_fat_conf_t* conf, FATFS** out_fs)
{
    size_t ctx = find_context_index_by_path(conf->base_path);
    if (ctx < FF_VOLUMES) {
        if (out_fs) {
            *out_fs = &s_fat_ctxs[ctx]->fs;
        }
        return ESP_ERR_INVALID_STATE;
    }

    ctx = find_unused_context_index();
    if (ctx == FF_VOLUMES) {
        return ESP_ERR_NO_MEM;
    }

    size_t max_files = conf->max_files;
    if (max_files < 1) {
        max_files = 1;  // ff_memalloc(max_files * sizeof(*fat_ctx->flags)) below will fail if max_files == 0
    }

    size_t ctx_size = sizeof(vfs_fat_ctx_t) + max_files * sizeof(FIL);
    vfs_fat_ctx_t* fat_ctx = (vfs_fat_ctx_t*) ff_memalloc(ctx_size);
    if (fat_ctx == NULL) {
        return ESP_ERR_NO_MEM;
    }
    memset(fat_ctx, 0, ctx_size);
#ifdef CONFIG_VFS_SUPPORT_DIR
    SLIST_INIT(&fat_ctx->open_dirs);
#endif
    fat_ctx->flags = ff_memalloc(max_files * sizeof(*fat_ctx->flags));
    if (fat_ctx->flags == NULL) {
        free(fat_ctx);
        return ESP_ERR_NO_MEM;
    }
    memset(fat_ctx->flags, 0, max_files * sizeof(*fat_ctx->flags));
    fat_ctx->max_files = max_files;
    strlcpy(fat_ctx->fat_drive, conf->fat_drive, sizeof(fat_ctx->fat_drive) - 1);
    strlcpy(fat_ctx->base_path, conf->base_path, sizeof(fat_ctx->base_path) - 1);

#if FF_USE_DYN_BUFFER
    fat_ctx->heap_win = ff_memalloc(FF_MAX_SS);
    if (fat_ctx->heap_win == NULL) {
        free(fat_ctx->flags);
        free(fat_ctx);
        return ESP_ERR_NO_MEM;
    }
    fat_ctx->fs.win = fat_ctx->heap_win;
#if !FF_FS_TINY
    for (size_t i = 0; i < max_files; ++i) {
        fat_ctx->files[i].buf = ff_memalloc(FF_MAX_SS);
        if (fat_ctx->files[i].buf == NULL) {
            vfs_fat_free_dyn_buffers(fat_ctx);
            free(fat_ctx->flags);
            free(fat_ctx);
            return ESP_ERR_NO_MEM;
        }
    }
#endif
#endif
#if FF_USE_LFN == 3
    fat_ctx->heap_lfn = ff_memalloc(FF_LFN_WORK_SIZE);
    if (fat_ctx->heap_lfn == NULL) {
        vfs_fat_free_dyn_buffers(fat_ctx);
        free(fat_ctx->flags);
        free(fat_ctx);
        return ESP_ERR_NO_MEM;
    }
    fat_ctx->fs.lfnwork = fat_ctx->heap_lfn;
#endif

    esp_vfs_t vfs;
    esp_err_t err = vfs_fat_get_default_api(&vfs);
    if (err == ESP_OK) {
        err = esp_vfs_register(conf->base_path, &vfs, fat_ctx);
    }

    if (err != ESP_OK) {
        vfs_fat_free_dyn_buffers(fat_ctx);
        free(fat_ctx->flags);
        free(fat_ctx);
        return err;
    }

    _lock_init(&fat_ctx->lock);
    s_fat_ctxs[ctx] = fat_ctx;

    //compatibility
    s_fat_ctx = fat_ctx;

    if (out_fs) {
        *out_fs = &fat_ctx->fs;
    }

    return ESP_OK;
}

esp_err_t vfs_fat_unregister_path_jrnl(const char* base_path)
{
    size_t ctx = find_context_index_by_path(base_path);
    if (ctx == FF_VOLUMES) {
        return ESP_ERR_INVALID_STATE;
    }
    vfs_fat_ctx_t* fat_ctx = s_fat_ctxs[ctx];
    esp_err_t err = esp_vfs_unregister(fat_ctx->base_path);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "esp_vfs_unregister failed (0x%x), cleaning up anyway", err);
    }
    _lock_close(&fat_ctx->lock);

    vfs_fat_free_dyn_buffers(fat_ctx);
    free(fat_ctx->flags);
    free(fat_ctx);
    s_fat_ctxs[ctx] = NULL;
    return err;
}

esp_err_t vfs_fat_register_pdrv_jrnl_handle(const uint8_t pdrv, const esp_jrnl_handle_t jrnl_handle)
{
    if (pdrv >= JRNL_MAX_HANDLES) {
        return ESP_ERR_INVALID_ARG;
    }

    if (s_jrnl_handles[pdrv] != JRNL_INVALID_HANDLE) {
        return ESP_ERR_INVALID_STATE;
    }

    s_jrnl_handles[pdrv] = jrnl_handle;

    return ESP_OK;
}

esp_err_t vfs_fat_unregister_pdrv_jrnl_handle(const esp_jrnl_handle_t jrnl_handle)
{
    if (jrnl_handle == JRNL_INVALID_HANDLE) {
        return ESP_ERR_INVALID_ARG;
    }

    for (int i=0; i<JRNL_MAX_HANDLES; i++) {
        if (jrnl_handle == s_jrnl_handles[i]) {
            s_jrnl_handles[i] = JRNL_INVALID_HANDLE;
            return ESP_OK;
        }
    }

    return ESP_ERR_NOT_FOUND;
}
