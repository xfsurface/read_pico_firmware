/*
 * SPDX-FileCopyrightText: 2026 mindreset
 * SPDX-License-Identifier: Apache-2.0
 *
 * SDMMC 探测、挂载、格式化。
 *
 * SDMMC probe, mount, and format.
 */

#include "read_pico_sd.h"

#include <errno.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

#include "driver/sdmmc_host.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "read_pico_board.h"
#include "sdmmc_cmd.h"
#include "ff.h"
#include "diskio_sdmmc.h"

#define SD_MOUNT_POINT "/sdcard"
#define SD_PIN_CLK GPIO_NUM_38
#define SD_PIN_CMD GPIO_NUM_42
#define SD_PIN_D0 GPIO_NUM_44

static const char* TAG = "sd_card";
static sdmmc_card_t* card;
static read_pico_sd_space_store_t space_store;
static bool allow_space_restore;
static uint32_t mount_seq;
static bool mount_clean_resumed;
static uint64_t mount_card_sig;
#if defined(FS_FAT16) && defined(FS_FAT32)
static FATFS* mounted_fs;
static const sdmmc_card_t* mounted_fs_card;
static bool mount_space_restored;
static uint64_t mount_space_total;
static uint64_t mount_space_free;
#endif
static int probe_state;
static bool filesystem_unreadable;
static bool space_busy, space_cancel;
static portMUX_TYPE state_lock = portMUX_INITIALIZER_UNLOCKED;
static bool media_invalidated;
static read_pico_sd_info_t cached_info;
static bool health_busy, suspended, mounted_once;
static unsigned health_failures, detect_samples;
static int64_t health_due_ms, health_failed_ms, detect_since_ms, detect_sample_ms;
static bool detect_pending, detect_value;

// GPIO须连续有效400ms且至少3次采样；I2C读错不能当成拔卡。
// Require 400ms and three valid CD samples; an I2C fault never means removal.
static void observe_detect_locked(esp_err_t error, bool present);

// 失效只影响快照，消费者释放句柄前不得卸载卡。/ Invalidation changes snapshots only; consumers must close handles before unmount.
static void observe_media_locked(bool present) {
    bool inserted = present && !cached_info.present;
    if (!present && (cached_info.mounted || probe_state == 1)) media_invalidated = true;
    // 首次开机无卡时没有文件句柄；后插卡可重新探测。
    // A card inserted after an empty boot has no stale handles and can be probed.
    if (inserted && probe_state == 2 && !media_invalidated && !cached_info.mounted) {
        probe_state = 0;
        cached_info.error = ESP_ERR_INVALID_STATE;
    }
    cached_info.present = present;
    if (!present || media_invalidated) {
        memset(&cached_info, 0, sizeof(cached_info));
        cached_info.present = present;
        cached_info.error = present ? ESP_ERR_INVALID_STATE : ESP_ERR_NOT_FOUND;
    }
}

static void observe_detect_locked(esp_err_t error, bool present) {
    if (error != ESP_OK) { detect_pending = false; return; }
    if ((!mounted_once && !card && probe_state != 1 && !media_invalidated) || present == cached_info.present) {
        detect_pending = false;
        observe_media_locked(present);
        return;
    }
    int64_t now = esp_timer_get_time() / 1000;
    if (!detect_pending || detect_value != present) {
        detect_pending = true; detect_value = present; detect_samples = 1;
        detect_since_ms = detect_sample_ms = now;
    } else if (now - detect_sample_ms >= 100) {
        ++detect_samples; detect_sample_ms = now;
    }
    if (detect_samples >= 3 && now - detect_since_ms >= 400) {
        detect_pending = false;
        observe_media_locked(present);
    }
}

static void publish_info(const read_pico_sd_info_t* info) {
    bool present = false;
    esp_err_t detect_err = read_pico_sd_detect(&present);
    portENTER_CRITICAL(&state_lock);
    bool invalid_present = cached_info.present;
    cached_info = *info;
    if (info->mounted && info->error == ESP_OK) mounted_once = true;
    if (media_invalidated) cached_info.present = invalid_present;
    // 已经确认的拔卡失效不会被后续通信错误或探测成功覆盖。
    // A confirmed removal latch survives later detection faults and probe success.
    observe_detect_locked(detect_err, present);
    if (media_invalidated) observe_media_locked(cached_info.present);
    probe_state = 2;
    portEXIT_CRITICAL(&state_lock);
}

static esp_err_t fill_space(read_pico_sd_info_t *info, bool *aborted);

#if defined(FS_FAT16) && defined(FS_FAT32)
static inline uint16_t fat_sector_size(const FATFS *fs) {
#if FF_MAX_SS != FF_MIN_SS
    return fs->ssize;
#else
    (void)fs;
    return FF_MIN_SS;
#endif
}

static uint64_t fnv1a64_update(uint64_t h, const void *data, size_t len) {
    const uint8_t *p = (const uint8_t *)data;
    for (size_t i = 0; i < len; ++i) {
        h ^= p[i];
        h *= UINT64_C(0x100000001b3);
    }
    return h;
}

static uint64_t compute_card_sig(const sdmmc_card_t *c) {
    if (!c) return 0;
    uint64_t h = UINT64_C(0xcbf29ce484222325);
    const int32_t fields[] = {
        (int32_t)c->cid.mfg_id,
        (int32_t)c->cid.oem_id,
        (int32_t)c->cid.revision,
        (int32_t)c->cid.serial,
        (int32_t)c->cid.date,
    };
    const uint32_t cap = c->csd.capacity;
    const uint32_t ss = c->csd.sector_size;
    h = fnv1a64_update(h, fields, sizeof(fields));
    h = fnv1a64_update(h, &cap, sizeof(cap));
    h = fnv1a64_update(h, &ss, sizeof(ss));
    h = fnv1a64_update(h, c->cid.name, sizeof(c->cid.name));
    return h ? h : UINT64_C(1);
}

static bool hash_fat_sector(uint64_t *h, const sdmmc_card_t *c, const FATFS *fs,
                            uint8_t *buf, uint16_t ss, LBA_t sect) {
    if (!c || !fs || !buf || (uint64_t)sect >= (uint64_t)c->csd.capacity) return false;
    uint64_t s64 = (uint64_t)sect;
    *h = fnv1a64_update(*h, &s64, sizeof(s64));
    if (sdmmc_read_sectors((sdmmc_card_t *)c, buf, (size_t)sect, 1) != ESP_OK) return false;
    if (fs->wflag && fs->win && fs->winsect == sect) {
        memcpy(buf, fs->win, ss);
    }
    *h = fnv1a64_update(*h, buf, ss);
    return true;
}

static bool compute_fs_sig(const sdmmc_card_t *c, FATFS *fs, LBA_t extra_fat_sector, uint64_t *out_sig) {
    if (!c || !fs || !out_sig) return false;
    if (fs->fs_type != FS_FAT16 && fs->fs_type != FS_FAT32) return false;
    const uint16_t ss = fat_sector_size(fs);
    if (ss < 512u || (ss & (ss - 1u)) != 0u || c->csd.sector_size != ss ||
        !fs->csize || fs->n_fatent < 3u || !fs->fsize) {
        return false;
    }
    uint8_t *buf = heap_caps_malloc(ss, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    if (!buf) return false;

    uint64_t h = UINT64_C(0xcbf29ce484222325);
    const uint8_t fs_type = fs->fs_type;
    const uint16_t csize = fs->csize;
    const uint64_t geom[] = {
        (uint64_t)fs->volbase,
        (uint64_t)fs->fatbase,
        (uint64_t)fs->dirbase,
        (uint64_t)fs->database,
        (uint64_t)fs->n_fatent,
        (uint64_t)fs->fsize,
        (uint64_t)extra_fat_sector,
    };
    h = fnv1a64_update(h, &fs_type, sizeof(fs_type));
    h = fnv1a64_update(h, &ss, sizeof(ss));
    h = fnv1a64_update(h, &csize, sizeof(csize));
    h = fnv1a64_update(h, geom, sizeof(geom));

    bool ok = hash_fat_sector(&h, c, fs, buf, ss, fs->volbase);
    if (ok && fs->fs_type == FS_FAT32 && fs->volbase + 1u < fs->fatbase) {
        ok = hash_fat_sector(&h, c, fs, buf, ss, fs->volbase + 1u);
    }
    if (ok) {
        ok = hash_fat_sector(&h, c, fs, buf, ss, fs->fatbase);
    }
    if (ok) {
        LBA_t root_sect = 0;
        bool has_root = false;
        if (fs->fs_type == FS_FAT16) {
            root_sect = fs->dirbase;
            has_root = true;
        } else if (fs->dirbase >= 2u && fs->dirbase < fs->n_fatent) {
            root_sect = fs->database + (LBA_t)(fs->dirbase - 2u) * fs->csize;
            has_root = true;
        }
        if (has_root) ok = hash_fat_sector(&h, c, fs, buf, ss, root_sect);
    }
    if (ok && extra_fat_sector > fs->fatbase && extra_fat_sector < fs->fatbase + fs->fsize) {
        ok = hash_fat_sector(&h, c, fs, buf, ss, extra_fat_sector);
    }

    heap_caps_free(buf);
    if (!ok) return false;
    *out_sig = h ? h : UINT64_C(1);
    return true;
}

static bool cache_matches_mount(const read_pico_sd_space_cache_t *cache, const sdmmc_card_t *c,
                                const FATFS *fs, uint64_t c_sig, uint64_t *out_total, uint64_t *out_free) {
    if (!cache || !c || !fs || !c_sig) return false;
    if (cache->magic != READ_PICO_SD_SPACE_CACHE_MAGIC ||
        cache->version != READ_PICO_SD_SPACE_CACHE_VERSION ||
        cache->clean != 1u || cache->card_sig != c_sig) {
        return false;
    }
    const uint16_t ss = fat_sector_size(fs);
    const uint64_t cap = (uint64_t)c->csd.capacity * c->csd.sector_size;
    if (!cap || cache->capacity_bytes != cap) return false;
    if ((fs->fs_type != FS_FAT16 && fs->fs_type != FS_FAT32) || cache->fs_type != fs->fs_type) return false;
    if (cache->sector_size != ss || ss != c->csd.sector_size ||
        !fs->csize || cache->csize != fs->csize ||
        fs->n_fatent < 3u || !fs->fsize) {
        return false;
    }
    if (cache->volbase != (uint64_t)fs->volbase ||
        cache->fatbase != (uint64_t)fs->fatbase ||
        cache->dirbase != (uint64_t)fs->dirbase ||
        cache->database != (uint64_t)fs->database ||
        cache->n_fatent != (uint64_t)fs->n_fatent ||
        cache->fsize != (uint64_t)fs->fsize) {
        return false;
    }
    if (cache->free_clst > (uint64_t)(fs->n_fatent - 2u)) return false;
    const uint64_t total = (uint64_t)(fs->n_fatent - 2u) * fs->csize * ss;
    const uint64_t avail = cache->free_clst * fs->csize * ss;
    if (!total || avail > total || total > cap) return false;
    *out_total = total;
    *out_free = avail;
    return true;
}

// 分片扫描期间检查卡是否仍处于当前挂载且未被取消，避免访问失效或已换卡句柄。
// Verify the card remains on the same active mount and uncancelled during chunked FAT scanning.
static bool space_scan_aborted(const sdmmc_card_t *expected_card) {
    portENTER_CRITICAL(&state_lock);
    bool aborted = suspended || media_invalidated || space_cancel ||
        !cached_info.mounted || card != expected_card;
    portEXIT_CRITICAL(&state_lock);
    return aborted;
}

static esp_err_t fat_get_volume(const sdmmc_card_t *expected_card, FATFS **out_fs) {
    if (!expected_card || space_scan_aborted(expected_card)) return ESP_ERR_INVALID_STATE;
    BYTE drive = ff_diskio_get_pdrv_card(expected_card);
    if (drive == 0xff) return ESP_ERR_INVALID_STATE;
    char path[12];
    snprintf(path, sizeof(path), "%u:", (unsigned)drive);
    FF_DIR root;
    if (f_opendir(&root, path) != FR_OK) return ESP_ERR_INVALID_STATE;
    FATFS *fs = root.obj.fs;
    (void)f_closedir(&root);
    if (!fs) return ESP_ERR_INVALID_STATE;
    portENTER_CRITICAL(&state_lock);
    if (card == expected_card && !media_invalidated) {
        mounted_fs = fs;
        mounted_fs_card = expected_card;
    }
    portEXIT_CRITICAL(&state_lock);
    *out_fs = fs;
    return ESP_OK;
}

static uint8_t *alloc_fat_dma_buf(uint16_t ss, uint32_t *out_batch_sectors) {
    // 优先分配 16 KiB 内部 DMA 缓冲做多块读取；内存紧张时按档位降级，不挤占外部面板缓冲。
    // Prefer a 16 KiB internal DMA buffer for multi-block reads, stepping down under memory pressure.
    const uint32_t targets[] = {16384u, 8192u, 4096u, ss};
    for (size_t i = 0; i < sizeof(targets) / sizeof(targets[0]); ++i) {
        uint32_t bytes = targets[i] < ss ? ss : (targets[i] / ss) * ss;
        uint8_t *buf = heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
        if (buf) {
            *out_batch_sectors = bytes / ss;
            return buf;
        }
    }
    *out_batch_sectors = 0;
    return NULL;
}

// 在锁外纯内存累计一块 FAT16/FAT32 缓冲中的空闲簇，跳过 FAT[0..1] 保留项。
// Count free clusters across one FAT16/FAT32 read batch without holding the volume lock, skipping FAT[0..1].
static void count_fat_buffer_free(const uint8_t *buf, uint32_t bytes, BYTE fs_type,
                                  DWORD n_fatent, DWORD *clst, DWORD *nfree) {
    const uint32_t entry_bytes = (fs_type == FS_FAT32) ? 4u : 2u;
    const uint32_t entries = bytes / entry_bytes;
    for (uint32_t i = 0; i < entries && *clst < n_fatent; ++i, ++(*clst)) {
        if (*clst < 2u) continue;
        const uint8_t *p = buf + (size_t)i * entry_bytes;
        if (fs_type == FS_FAT32) {
            uint32_t val = (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
            if ((val & 0x0FFFFFFFu) == 0u) ++(*nfree);
        } else {
            uint16_t val = (uint16_t)p[0] | ((uint16_t)p[1] << 8);
            if (val == 0u) ++(*nfree);
        }
    }
}

static bool fat_try_cached_space(const FATFS *fs, uint16_t ss, uint64_t *out_total, uint64_t *out_available) {
    if (fs->free_clst > fs->n_fatent - 2) return false;
    *out_total = (uint64_t)(fs->n_fatent - 2) * fs->csize * ss;
    *out_available = (uint64_t)fs->free_clst * fs->csize * ss;
    return true;
}

// 统一获取 FatFs 卷锁并校验挂载与卷身份是否变化；仅返回 ESP_OK 时由调用方持有卷锁。
// Acquire the FatFs volume lock and validate mount/volume identity; caller holds the lock only when ESP_OK returns.
static esp_err_t fat_lock_checked(FATFS *fs, const sdmmc_card_t *expected_card, bool match_meta,
                                  WORD fs_id, DWORD n_fatent, LBA_t fatbase, uint16_t ss, bool *aborted) {
#if FF_FS_REENTRANT
    if (!ff_mutex_take((int)fs->ldrv)) return ESP_ERR_TIMEOUT;
#endif
    esp_err_t err = ESP_OK;
    if (space_scan_aborted(expected_card)) {
        *aborted = true;
        err = ESP_ERR_NOT_FINISHED;
    } else if (!fs->fs_type || fs->n_fatent < 2 || !fs->csize ||
               (match_meta && (fs->id != fs_id || fs->n_fatent != n_fatent ||
                               fs->fatbase != fatbase || fat_sector_size(fs) != ss))) {
        err = ESP_ERR_INVALID_STATE;
    }
    if (err != ESP_OK) {
#if FF_FS_REENTRANT
        ff_mutex_give((int)fs->ldrv);
#endif
    }
    return err;
}

static inline void fat_unlock(const FATFS *fs) {
#if FF_FS_REENTRANT
    ff_mutex_give((int)fs->ldrv);
#else
    (void)fs;
#endif
}

// 快速内存路径：卷指针已缓存且 FatFs free_clst 有效时直接结算空间，免去空转后台任务创建。
// Fast in-RAM path: when the cached volume pointer holds a valid free_clst, update space without spawning a task.
static bool try_fast_cached_space(read_pico_sd_info_t *info) {
    portENTER_CRITICAL(&state_lock);
    FATFS *fs = mounted_fs;
    const sdmmc_card_t *expected_card = mounted_fs_card;
    bool valid = fs && expected_card && expected_card == card &&
        cached_info.mounted && !suspended && !media_invalidated && !space_cancel;
    portEXIT_CRITICAL(&state_lock);
    if (!valid) return false;

    bool aborted = false;
    if (fat_lock_checked(fs, expected_card, false, 0, 0, 0, 0, &aborted) != ESP_OK) return false;
    uint64_t total = 0, available = 0;
    bool ok = fat_try_cached_space(fs, fat_sector_size(fs), &total, &available);
    fat_unlock(fs);
    if (aborted || space_scan_aborted(expected_card)) return false;
    if (!ok || !total || available > total || total > info->capacity_bytes) return false;

    if (!info->space_valid || info->space_error != ESP_OK ||
        info->filesystem_bytes != total || info->free_bytes != available) {
        info->space_valid = true;
        info->space_error = ESP_OK;
        info->filesystem_bytes = total;
        info->free_bytes = available;
        publish_info(info);
    }
    return true;
}

// 分片只读扫描 FAT16/FAT32：每批仅短暂持锁读取数毫秒并立即放锁让路，避免主线程与切页卡死。
// Chunked read-only FAT16/FAT32 scan: hold the volume lock only briefly per batch and yield so UI/page switches never stall.
static esp_err_t scan_fat_space_chunked(uint64_t *out_total, uint64_t *out_available, bool *aborted) {
    sdmmc_card_t *expected_card = card;
    FATFS *fs = NULL;
    esp_err_t err = fat_get_volume(expected_card, &fs);
    if (err != ESP_OK) {
        *aborted = space_scan_aborted(expected_card);
        return err;
    }

    err = fat_lock_checked(fs, expected_card, false, 0, 0, 0, 0, aborted);
    if (err != ESP_OK) return err;
    const uint16_t ss = fat_sector_size(fs);
    if (fat_try_cached_space(fs, ss, out_total, out_available)) {
        fat_unlock(fs);
        return ESP_OK;
    }
    const BYTE fs_type = fs->fs_type;
    const WORD fs_id = fs->id;
    const DWORD n_fatent = fs->n_fatent;
    const WORD csize = fs->csize;
    const LBA_t fatbase = fs->fatbase;
    const DWORD fsize = fs->fsize;
    fat_unlock(fs);

    if ((fs_type != FS_FAT16 && fs_type != FS_FAT32) ||
        ss < 512u || (ss & (ss - 1u)) != 0u || (ss % 4u) != 0u || !fsize) {
        return esp_vfs_fat_info(SD_MOUNT_POINT, out_total, out_available);
    }
    const uint32_t entry_bytes = (fs_type == FS_FAT32) ? 4u : 2u;
    const uint64_t need_sectors = ((uint64_t)n_fatent * entry_bytes + ss - 1u) / ss;
    if (need_sectors > fsize) {
        return esp_vfs_fat_info(SD_MOUNT_POINT, out_total, out_available);
    }

    uint32_t batch_sectors = 0;
    uint8_t *buf = alloc_fat_dma_buf(ss, &batch_sectors);
    if (!buf || !batch_sectors) {
        heap_caps_free(buf);
        return ESP_ERR_NO_MEM;
    }

    DWORD clst = 0, nfree = 0;
    uint64_t done_sectors = 0;
    while (done_sectors < need_sectors) {
        if (space_scan_aborted(expected_card)) {
            *aborted = true;
            err = ESP_ERR_NOT_FINISHED;
            break;
        }
        uint64_t rem = need_sectors - done_sectors;
        uint32_t batch = (uint32_t)(rem < batch_sectors ? rem : batch_sectors);
        const LBA_t sect = fatbase + (LBA_t)done_sectors;

        err = fat_lock_checked(fs, expected_card, true, fs_id, n_fatent, fatbase, ss, aborted);
        if (err != ESP_OK) break;
        if (fat_try_cached_space(fs, ss, out_total, out_available)) {
            fat_unlock(fs);
            heap_caps_free(buf);
            return ESP_OK;
        }
        esp_err_t read_err = sdmmc_read_sectors(expected_card, buf, (size_t)sect, (size_t)batch);
        // 若并发写刚好修改了尚在 FatFs 脏窗口里的 FAT 扇区，用内存窗覆盖保持一致性。
        // Overlay a dirty FatFs sector window if it overlaps this read span.
        if (read_err == ESP_OK && fs->wflag && fs->win &&
            fs->winsect >= sect && fs->winsect < sect + batch) {
            memcpy(buf + (size_t)(fs->winsect - sect) * ss, fs->win, ss);
        }
        fat_unlock(fs);
        if (read_err != ESP_OK) {
            err = read_err;
            break;
        }

        count_fat_buffer_free(buf, batch * ss, fs_type, n_fatent, &clst, &nfree);
        done_sectors += batch;
        // 每批主动让出调度权与总线，确保主线程触摸、切页与字体读取能在毫秒级获得卷锁。
        // Yield after every batch so UI touches, page switches and font reads acquire the volume lock within milliseconds.
        if (done_sectors < need_sectors) vTaskDelay(pdMS_TO_TICKS(2));
    }

    if (err == ESP_OK) {
        err = fat_lock_checked(fs, expected_card, true, fs_id, n_fatent, fatbase, ss, aborted);
        if (err == ESP_OK) {
            if (!fat_try_cached_space(fs, ss, out_total, out_available)) {
                if (nfree <= fs->n_fatent - 2) {
                    fs->free_clst = nfree;
                    fs->fsi_flag |= 1;
                }
                *out_total = (uint64_t)(fs->n_fatent - 2) * csize * ss;
                *out_available = (uint64_t)nfree * csize * ss;
            }
            fat_unlock(fs);
        }
    }

    heap_caps_free(buf);
    return err;
}
#endif

static esp_err_t fill_space(read_pico_sd_info_t *info, bool *aborted) {
    uint64_t total = 0, available = 0;
    *aborted = false;
#if defined(FS_FAT16) && defined(FS_FAT32)
    esp_err_t err = scan_fat_space_chunked(&total, &available, aborted);
#else
    esp_err_t err = esp_vfs_fat_info(SD_MOUNT_POINT, &total, &available);
#endif
    // 出错或损坏的计数不等于「卡已满」，也不能发生无符号减法下溢。
    // Failed/corrupt counters never mean a full card, and must not underflow subtraction.
    if (err == ESP_OK && (!total || available > total || total > info->capacity_bytes)) err = ESP_FAIL;
    info->space_valid = err == ESP_OK;
    info->space_error = err;
    info->filesystem_bytes = err == ESP_OK ? total : 0;
    info->free_bytes = err == ESP_OK ? available : 0;
    return err;
}

// 默认使旧 FSInfo 计数失效；仅当干净睡眠检查点与只读扇区指纹完全匹配时免扫恢复。
// Default to invalidating potentially stale FSInfo; only skip full-FAT scan when clean checkpoint and read-only sector fingerprint match.
static void invalidate_mount_space(bool allow_cache) {
    BYTE drive = ff_diskio_get_pdrv_card(card);
    if (drive == 0xff) return;
    char path[12]; snprintf(path,sizeof(path),"%u:",(unsigned)drive);
    FF_DIR root;
    if (f_opendir(&root,path) != FR_OK) return;
    FATFS *fs = root.obj.fs;
    (void)f_closedir(&root);
    if (!fs) return;
#if defined(FS_FAT16) && defined(FS_FAT32)
    const sdmmc_card_t *expected_card = card;
    const uint64_t c_sig = compute_card_sig(expected_card);
    portENTER_CRITICAL(&state_lock);
    if (card && !media_invalidated) {
        mounted_fs = fs;
        mounted_fs_card = card;
        mount_card_sig = c_sig;
    }
    bool restore_allowed = allow_cache && allow_space_restore;
    portEXIT_CRITICAL(&state_lock);

    read_pico_sd_space_cache_t cache = {0};
    bool has_cache = restore_allowed && space_store.load && space_store.load(&cache);
    bool restored = false;
    uint64_t total = 0, avail = 0;
#else
    (void)allow_cache;
#endif
#if FF_FS_REENTRANT
    if (!ff_mutex_take(fs->ldrv)) return;
#endif
    fs->free_clst = UINT32_MAX;
#if defined(FS_FAT16) && defined(FS_FAT32)
    uint64_t fs_sig = 0;
    if (has_cache &&
        cache_matches_mount(&cache, expected_card, fs, c_sig, &total, &avail) &&
        compute_fs_sig(expected_card, fs, (LBA_t)cache.extra_fat_sector, &fs_sig) &&
        fs_sig == cache.fs_sig) {
        fs->free_clst = (DWORD)cache.free_clst;
        restored = true;
    }
#endif
#if FF_FS_REENTRANT
    ff_mutex_give(fs->ldrv);
#endif
#if defined(FS_FAT16) && defined(FS_FAT32)
    if (restored) {
        portENTER_CRITICAL(&state_lock);
        if (card == expected_card && !media_invalidated) {
            mount_space_restored = true;
            mount_space_total = total;
            mount_space_free = avail;
            mount_clean_resumed = true;
        }
        portEXIT_CRITICAL(&state_lock);
    }
    // 消费后或指纹失配时立即擦除 NVS 干净标记，防止运行期间意外掉电复用过期容量。
    // Erase persisted clean checkpoint once consumed or mismatched so unexpected power loss never reuses stale space.
    if (has_cache && space_store.erase) {
        space_store.erase();
    }
#endif
}

static void fill_info(read_pico_sd_info_t* info, esp_err_t mount_err) {
    memset(info, 0, sizeof(*info));
    bool present = false;
    esp_err_t detect_err = read_pico_sd_detect(&present);
    // 成功挂载是有卡的证据；检测通信失败不覆盖挂载结果。
    // A successful mount proves presence; failed detection must not override it.
    info->present = mount_err == ESP_OK && card ? true :
        detect_err == ESP_OK ? present : mount_err != ESP_ERR_NOT_FOUND;
    info->error = mount_err;
    // 挂载错误本身不证明文件系统问题；仅只读识别到 exFAT 或空白卡才提示。
    // Mount errors alone are inconclusive; only read-only confirmation of exFAT/blank media enables the hint.
    info->needs_format = info->present && filesystem_unreadable;
    if (mount_err != ESP_OK || card == NULL) return;

    info->mounted = true;
    info->needs_format = false;
    strlcpy(info->name, card->cid.name, sizeof(info->name));
    info->capacity_bytes = (uint64_t)card->csd.capacity * card->csd.sector_size;
#if defined(FS_FAT16) && defined(FS_FAT32)
    portENTER_CRITICAL(&state_lock);
    bool restored = mount_space_restored;
    uint64_t total = mount_space_total;
    uint64_t avail = mount_space_free;
    portEXIT_CRITICAL(&state_lock);
    if (restored && total && avail <= total && total <= info->capacity_bytes) {
        info->space_valid = true;
        info->space_error = ESP_OK;
        info->filesystem_bytes = total;
        info->free_bytes = avail;
        return;
    }
#endif
    // 空间统计失败不覆盖「挂载成功」，仍允许正常读取文件。
    // Allocation-query failure must not turn a mounted filesystem into a mount failure.
    // 先发布文件系统可读；FAT全盘统计在文件管理请求时单独进行，不能延迟唤醒/字体。
    // Publish readable media first; defer full-FAT accounting until Files requests it, never behind wake/font readiness.
    info->space_error=ESP_ERR_NOT_FINISHED;
}

static void ensure_media_dirs(void) {
    if (mkdir("/sdcard/assets", 0777) != 0 && errno != EEXIST) {
        ESP_LOGW(TAG, "mkdir assets: %d", errno);
    }
    if (mkdir("/sdcard/assets/fonts", 0777) != 0 && errno != EEXIST) {
        ESP_LOGW(TAG, "mkdir assets/fonts: %d", errno);
    }
    if (mkdir("/sdcard/fonts", 0777) != 0 && errno != EEXIST) {
        ESP_LOGW(TAG, "mkdir fonts: %d", errno);
    }
    if (mkdir("/sdcard/books", 0777) != 0 && errno != EEXIST) {
        ESP_LOGW(TAG, "mkdir books: %d", errno);
    }
    if (mkdir("/sdcard/pictures", 0777) != 0 && errno != EEXIST) {
        ESP_LOGW(TAG, "mkdir pictures: %d", errno);
    }
}

// 只识别明确不支持的文件系统，不写卡，也不根据通用 ESP_FAIL 猜测。
// Identify known unsupported media without writing or interpreting generic ESP_FAIL as a filesystem error.
static bool unsupported_boot_sector(const uint8_t *sector) {
    if (!memcmp(sector + 3, "EXFAT   ", 8)) return true;
    for (unsigned i = 0; i < 512; ++i) if (sector[i]) return false;
    return true;
}
static bool probe_unsupported_filesystem(sdmmc_host_t host, const sdmmc_slot_config_t *slot) {
    sdmmc_card_t *probe = calloc(1, sizeof(*probe));
    uint8_t *sector = heap_caps_malloc(512, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    bool owned = false, unsupported = false;
    if (!probe || !sector) goto done;
    host.max_freq_khz = 10000;
    if (host.init() != ESP_OK) goto done; // 不接管其他已初始化会话。/ Never take over another initialized session.
    owned = true;
    if (sdmmc_host_init_slot(host.slot, slot) != ESP_OK || sdmmc_card_init(&host, probe) != ESP_OK ||
        probe->csd.sector_size != 512 || sdmmc_read_sectors(probe, sector, 0, 1) != ESP_OK) goto done;
    unsupported = unsupported_boot_sector(sector);
    if (!unsupported && sector[510] == 0x55 && sector[511] == 0xaa) {
        uint32_t starts[4] = {0};
        for (unsigned i = 0; i < 4; ++i) {
            const uint8_t *entry = sector + 446 + 16 * i;
            if (!entry[4]) continue;
            starts[i] = (uint32_t)entry[8] | (uint32_t)entry[9] << 8 | (uint32_t)entry[10] << 16 | (uint32_t)entry[11] << 24;
        }
        for (unsigned i = 0; i < 4 && !unsupported; ++i) {
            if (!starts[i] || starts[i] >= probe->csd.capacity) continue;
            if (sdmmc_read_sectors(probe, sector, starts[i], 1) != ESP_OK) goto done;
            // 分区必须明确标识 exFAT；普通 FAT 或未知损坏不建议格式化。
            // A partition must explicitly identify exFAT; do not suggest formatting FAT or unknown corruption.
            unsupported = !memcmp(sector + 3, "EXFAT   ", 8);
        }
    }
done:
    if (owned) host.deinit();
    free(probe); heap_caps_free(sector);
    return unsupported;
}

static void clear_mount_space_state_locked(void) {
    mount_clean_resumed = false;
    mount_card_sig = 0;
#if defined(FS_FAT16) && defined(FS_FAT32)
    mounted_fs = NULL;
    mounted_fs_card = NULL;
    mount_space_restored = false;
    mount_space_total = 0;
    mount_space_free = 0;
#endif
}

static void bump_mount_seq_locked(void) {
    if (++mount_seq == 0) mount_seq = 1;
}

static esp_err_t mount_card(bool format_if_failed, bool io_first) {
    filesystem_unreadable = false;
    if (card != NULL) return ESP_OK;
    portENTER_CRITICAL(&state_lock);
    clear_mount_space_state_locked();
    portEXIT_CRITICAL(&state_lock);

    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    // 1-bit 只能靠提时钟换带宽。20MHz 默认对随机小读太慢，40MHz 多数卡能稳住。
    // / 1-bit only buys bandwidth by raising the clock. 20 MHz is too slow for
    // random small reads; 40 MHz holds on most cards.
    host.max_freq_khz = SDMMC_FREQ_HIGHSPEED;

    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    slot.width = 1;
    slot.clk = SD_PIN_CLK;
    slot.cmd = SD_PIN_CMD;
    slot.d0 = SD_PIN_D0;
    slot.d1 = GPIO_NUM_NC;
    slot.d2 = GPIO_NUM_NC;
    slot.d3 = GPIO_NUM_NC;
    slot.cd = GPIO_NUM_NC;
    slot.wp = GPIO_NUM_NC;
    slot.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

    const esp_vfs_fat_sdmmc_mount_config_t mount_config = {
        .format_if_mount_failed = format_if_failed,
        .max_files = 8,
        .allocation_unit_size = 16 * 1024,
    };

    // 冷启动先等待并重试高速，再降速；CMD6 忙也可能返回 INVALID_STATE，不得直接放弃。
    // Settle/retry high speed before lowering clocks; CMD6 busy may return INVALID_STATE and must retry.
    const int clocks[] = {SDMMC_FREQ_HIGHSPEED, SDMMC_FREQ_HIGHSPEED, 20000, 10000};
    esp_err_t err = ESP_FAIL;
    for (size_t attempt = 0; attempt < sizeof(clocks) / sizeof(clocks[0]); ++attempt) {
        // 自动恢复先真实挂载一次；失败后才检查并防抖CD，未知电平仍允许I/O重试。
        // Recovery first tries a real mount; only a failure consults debounced CD, and unknown CD still permits I/O.
        if (!io_first || attempt > 0) {
            unsigned absent = 0;
            unsigned samples = io_first ? 3 : 1;
            for (unsigned i = 0; i < samples; ++i) {
                bool present = true;
                esp_err_t detect_err = read_pico_sd_detect(&present);
                if (detect_err == ESP_OK && !present) ++absent;
                if (i + 1 < samples) vTaskDelay(pdMS_TO_TICKS(100));
            }
            if (absent == samples) return ESP_ERR_NOT_FOUND;
        }
        host.max_freq_khz = clocks[attempt];
        card = NULL;
        err = esp_vfs_fat_sdmmc_mount(SD_MOUNT_POINT, &host, &slot, &mount_config, &card);
        if (err == ESP_OK) break;
        if (err == ESP_ERR_NO_MEM || err == ESP_ERR_INVALID_ARG) break;
        ESP_LOGW(TAG, "SD probe %u at %d kHz failed: %s", (unsigned)attempt + 1,
                 clocks[attempt], esp_err_to_name(err));
        card = NULL;
        // VFS mount 在失败时只清理自己建立的 host；不额外 deinit 别的存储会话。
        // Failed VFS mount cleans up its own host; never forcibly deinit another storage session.
        if (attempt + 1 < sizeof(clocks) / sizeof(clocks[0])) vTaskDelay(pdMS_TO_TICKS(250));
    }
    if (err != ESP_OK) {
        card = NULL;
        ESP_LOGW(TAG, "Mount failed: %s", esp_err_to_name(err));
        if (!format_if_failed && err == ESP_FAIL) filesystem_unreadable = probe_unsupported_filesystem(host, &slot);
    } else {
        ensure_media_dirs();
        invalidate_mount_space(!format_if_failed);
        portENTER_CRITICAL(&state_lock);
        bump_mount_seq_locked();
        portEXIT_CRITICAL(&state_lock);
    }
    return err;
}

static esp_err_t close_card(void) {
    if (card != NULL) {
        portENTER_CRITICAL(&state_lock);
        clear_mount_space_state_locked();
        portEXIT_CRITICAL(&state_lock);
        esp_err_t err = esp_vfs_fat_sdcard_unmount(SD_MOUNT_POINT, card);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "unmount %s", esp_err_to_name(err));
            return err;
        }
        card = NULL;
    }
    return ESP_OK;
}

static void probe_task(void* arg) {
    (void)arg;
    read_pico_sd_info_t info = { 0 };
    esp_err_t detect_err = read_pico_sd_detect(&info.present);
    if (detect_err == ESP_OK && !info.present) {
        info.error = ESP_ERR_NOT_FOUND;
        publish_info(&info);
        ESP_LOGI(TAG, "SD_CD absent, skip mount");
        vTaskDelete(NULL);
        return;
    }

    esp_err_t err = mount_card(false, false);
    fill_info(&info, err);
    if (err == ESP_OK) {
        ESP_LOGI(
            TAG,
            "Mounted %s, capacity=%llu MB, free=%llu MB",
            info.name,
            (unsigned long long)(info.capacity_bytes / (1024 * 1024)),
            (unsigned long long)(info.free_bytes / (1024 * 1024))
        );
    }
    publish_info(&info);
    vTaskDelete(NULL);
}

esp_err_t read_pico_sd_start_probe(void) {
    bool present = true;
    esp_err_t detect_err = read_pico_sd_detect(&present);
    portENTER_CRITICAL(&state_lock);
    observe_detect_locked(detect_err, present);
    esp_err_t err = ESP_OK;
    if (probe_state == 1) err = ESP_ERR_NOT_FINISHED;
    else if (media_invalidated) err = cached_info.error;
    else if (probe_state == 2) err = cached_info.mounted ? ESP_OK :
        cached_info.error != ESP_OK ? cached_info.error : ESP_FAIL;
    else if (!present) {
        probe_state = 2;
        err = ESP_ERR_NOT_FOUND;
    } else {
        memset(&cached_info, 0, sizeof(cached_info));
        cached_info.present = true;
        cached_info.error = ESP_ERR_NOT_FINISHED;
        probe_state = 1;
    }
    bool start = err == ESP_OK && probe_state == 1;
    portEXIT_CRITICAL(&state_lock);
    if (!start) return err;
    BaseType_t created = xTaskCreate(
        probe_task, "sd_probe", 4096, NULL, 5, NULL
    );
    if (created != pdPASS) {
        portENTER_CRITICAL(&state_lock);
        probe_state = 0;
        cached_info.error = ESP_ERR_NO_MEM;
        portEXIT_CRITICAL(&state_lock);
        return ESP_ERR_NO_MEM;
    }
    return ESP_ERR_NOT_FINISHED;
}

esp_err_t read_pico_sd_get_info(read_pico_sd_info_t* info) {
    if (info == NULL) return ESP_ERR_INVALID_ARG;
    bool present = false;
    esp_err_t detect_err = read_pico_sd_detect(&present);
    portENTER_CRITICAL(&state_lock);
    observe_detect_locked(detect_err, present);
    *info = cached_info;
    esp_err_t err = probe_state == 0 && detect_err != ESP_OK ? detect_err :
        !info->present || media_invalidated ? (info->error != ESP_OK ? info->error : ESP_ERR_INVALID_STATE) :
        probe_state == 0 ? ESP_ERR_INVALID_STATE :
        probe_state == 1 ? ESP_ERR_NOT_FINISHED : info->error;
    portEXIT_CRITICAL(&state_lock);
    return err;
}

// 驱动操作期间占用忙状态，不在临界区执行 I/O。/ Reserve busy state across driver I/O outside the critical section.
static bool begin_operation(void) {
    portENTER_CRITICAL(&state_lock);
    bool ready = probe_state != 1 && !space_busy && !health_busy;
    if (ready) probe_state = 1;
    portEXIT_CRITICAL(&state_lock);
    return ready;
}

static bool begin_space_refresh(void) {
    portENTER_CRITICAL(&state_lock);
    bool ready=probe_state!=1&&!space_busy&&!health_busy&&cached_info.mounted&&!media_invalidated;
    if(ready){space_busy=true;space_cancel=false;}
    portEXIT_CRITICAL(&state_lock);
    return ready;
}
static esp_err_t finish_space_refresh(void) {
    read_pico_sd_info_t info;
    esp_err_t err=read_pico_sd_get_info(&info);
    if(err==ESP_OK&&info.mounted){
        bool aborted=false;
        err=fill_space(&info,&aborted);
        // 因拔卡或切 USB 中途取消时保留原快照，避免把取消误记成持久空间错误。
        // Keep the existing snapshot when aborted by removal or USB handoff so cancellation never looks like a space error.
        if(!aborted)publish_info(&info);
    }
    portENTER_CRITICAL(&state_lock);space_busy=false;space_cancel=false;portEXIT_CRITICAL(&state_lock);
    return err;
}
esp_err_t read_pico_sd_refresh_space(void) {
    read_pico_sd_info_t info;
    esp_err_t err=read_pico_sd_get_info(&info);
    if(err!=ESP_OK||!info.mounted)return err!=ESP_OK?err:ESP_ERR_INVALID_STATE;
    if(!begin_space_refresh())return ESP_ERR_NOT_FINISHED;
    return finish_space_refresh();
}
static void space_task(void *arg) {
    (void)arg;(void)finish_space_refresh();vTaskDelete(NULL);
}
esp_err_t read_pico_sd_start_space_refresh(void) {
    read_pico_sd_info_t info;
    esp_err_t err=read_pico_sd_get_info(&info);
    if(err!=ESP_OK||!info.mounted)return err!=ESP_OK?err:ESP_ERR_INVALID_STATE;
    if(!begin_space_refresh())return ESP_ERR_NOT_FINISHED;
#if defined(FS_FAT16) && defined(FS_FAT32)
    if (try_fast_cached_space(&info)) {
        portENTER_CRITICAL(&state_lock);space_busy=false;space_cancel=false;portEXIT_CRITICAL(&state_lock);
        return ESP_OK;
    }
#endif
    // 与挂载忙状态分离，统计期间仍报告已挂载；优先级保持与 UI 同级且分片让路。
    // Accounting never masquerades as unmounted; keep UI-level priority and yield per chunk.
    if(xTaskCreate(space_task,"sd_space",4096,NULL,1,NULL)!=pdPASS){
        portENTER_CRITICAL(&state_lock);space_busy=false;space_cancel=false;portEXIT_CRITICAL(&state_lock);
        return ESP_ERR_NO_MEM;
    }
    return ESP_ERR_NOT_FINISHED;
}

esp_err_t read_pico_sd_remount(void) {
    if (!begin_operation()) return ESP_ERR_NOT_FINISHED;
    esp_err_t err = close_card();
    if (err != ESP_OK) {
        read_pico_sd_info_t info = { .present = true, .error = err };
        (void)read_pico_sd_detect(&info.present);
        publish_info(&info);
        return err;
    }
    portENTER_CRITICAL(&state_lock);
    memset(&cached_info, 0, sizeof(cached_info));
    media_invalidated = false;
    suspended = false; detect_pending = false; health_failures = 0;
    probe_state = 0;
    portEXIT_CRITICAL(&state_lock);
    return read_pico_sd_start_probe();
}

// 只读CMD13在后台确认总线掉线，不用整卡容量扫描；生命周期操作等待该任务退出。
// Background read-only CMD13 detects bus loss without a FAT scan; lifecycle operations wait for this owner.
static void health_task(void *arg) {
    (void)arg;
    esp_err_t err = sdmmc_get_status(card);
    int64_t now = esp_timer_get_time() / 1000;
    portENTER_CRITICAL(&state_lock);
    if (!media_invalidated && cached_info.mounted) {
        if (err == ESP_OK || err == ESP_ERR_NO_MEM || err == ESP_ERR_INVALID_ARG) {
            health_failures = 0; health_due_ms = now + 2000;
        }
        else {
            if (!health_failures++) health_failed_ms = now;
            health_due_ms = now + 500;
            if (health_failures >= 3 && now - health_failed_ms >= 400) {
                media_invalidated = true;
                memset(&cached_info, 0, sizeof(cached_info));
                cached_info.present = true; cached_info.error = err;
            }
        }
    }
    health_busy = false;
    portEXIT_CRITICAL(&state_lock);
    vTaskDelete(NULL);
}
void read_pico_sd_poll_health(void) {
    int64_t now = esp_timer_get_time() / 1000;
    portENTER_CRITICAL(&state_lock);
    bool start = !suspended && card && cached_info.mounted && !media_invalidated &&
        probe_state != 1 && !space_busy && !health_busy && now >= health_due_ms;
    if (start) health_busy = true;
    portEXIT_CRITICAL(&state_lock);
    if (start && xTaskCreate(health_task,"sd_health",3072,NULL,1,NULL) != pdPASS) {
        portENTER_CRITICAL(&state_lock);
        health_busy = false; health_due_ms = now + 2000;
        portEXIT_CRITICAL(&state_lock);
    }
}
bool read_pico_sd_needs_recovery(void) {
    portENTER_CRITICAL(&state_lock);
    bool needed = !suspended && probe_state != 1 && !cached_info.mounted &&
        (media_invalidated || cached_info.present);
    portEXIT_CRITICAL(&state_lock);
    return needed;
}
bool read_pico_sd_io_ready(void) {
    portENTER_CRITICAL(&state_lock);
    bool ready = !suspended && probe_state != 1 && cached_info.mounted && !media_invalidated;
    portEXIT_CRITICAL(&state_lock);
    return ready;
}
static void recovery_task(void *arg) {
    (void)arg;
    esp_err_t err = close_card();
    if (err == ESP_OK) {
        portENTER_CRITICAL(&state_lock);
        media_invalidated = false; detect_pending = false; health_failures = 0;
        memset(&cached_info,0,sizeof(cached_info));
        cached_info.present = true; cached_info.error = ESP_ERR_NOT_FINISHED;
        portEXIT_CRITICAL(&state_lock);
        err = mount_card(false, true);
    }
    read_pico_sd_info_t info;
    fill_info(&info,err);
    publish_info(&info);
    ESP_LOGI(TAG,"automatic recovery: %s",esp_err_to_name(err));
    vTaskDelete(NULL);
}
esp_err_t read_pico_sd_start_recovery(void) {
    if (!read_pico_sd_needs_recovery()) return ESP_ERR_INVALID_STATE;
    if (!begin_operation()) return ESP_ERR_NOT_FINISHED;
    if (xTaskCreate(recovery_task,"sd_recover",4096,NULL,3,NULL) == pdPASS) return ESP_OK;
    portENTER_CRITICAL(&state_lock);
    probe_state = 2;
    portEXIT_CRITICAL(&state_lock);
    return ESP_ERR_NO_MEM;
}

esp_err_t read_pico_sd_sync(void) {
    read_pico_sd_invalidate_space_cache();
    portENTER_CRITICAL(&state_lock);
    if (space_busy) space_cancel = true;
    portEXIT_CRITICAL(&state_lock);
    if (!begin_operation()) return ESP_ERR_NOT_FINISHED;
    esp_err_t err = close_card();
    if (err != ESP_OK) {
        read_pico_sd_info_t info = { .present = true, .mounted = true, .error = err };
        (void)read_pico_sd_detect(&info.present);
        publish_info(&info);
        return err;
    }
    read_pico_sd_info_t info = { .error = ESP_ERR_INVALID_STATE };
    publish_info(&info);
    portENTER_CRITICAL(&state_lock); suspended = true; portEXIT_CRITICAL(&state_lock);
    return ESP_OK;
}

esp_err_t read_pico_sd_format(void) {
    read_pico_sd_invalidate_space_cache();
    read_pico_sd_info_t current;
    (void)read_pico_sd_get_info(&current);
    portENTER_CRITICAL(&state_lock);
    bool invalid = media_invalidated;
    bool busy = probe_state == 1 || space_busy || health_busy;
    if (space_busy) space_cancel = true;
    if (!invalid && !busy) probe_state = 1;
    portEXIT_CRITICAL(&state_lock);
    if (invalid) return current.present ? ESP_ERR_INVALID_STATE : ESP_ERR_NOT_FOUND;
    if (busy) return ESP_ERR_NOT_FINISHED;
    bool present = false;
    if (read_pico_sd_detect(&present) == ESP_OK && !present) {
        read_pico_sd_info_t info = { .error = ESP_ERR_NOT_FOUND };
        publish_info(&info);
        return ESP_ERR_NOT_FOUND;
    }

    esp_err_t err = ESP_OK;
    bool bumped = false;
    if (card == NULL) {
        err = mount_card(true, false);
        bumped = err == ESP_OK;
    } else {
        err = esp_vfs_fat_sdcard_format(SD_MOUNT_POINT, card);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "format %s", esp_err_to_name(err));
        }
    }

    read_pico_sd_info_t info = { 0 };
    fill_info(&info, err);
    if (err == ESP_OK) {
        portENTER_CRITICAL(&state_lock);
        suspended = false;
        if (!bumped) bump_mount_seq_locked();
        portEXIT_CRITICAL(&state_lock);
        ensure_media_dirs();
        invalidate_mount_space(false);
        fill_info(&info, ESP_OK);
        ESP_LOGI(TAG, "formatted %s", info.name);
    }
    publish_info(&info);
    return err;
}

void read_pico_sd_bind_space_store(const read_pico_sd_space_store_t *store, bool allow_restore) {
    portENTER_CRITICAL(&state_lock);
    if (store) space_store = *store;
    else memset(&space_store, 0, sizeof(space_store));
    allow_space_restore = allow_restore;
    portEXIT_CRITICAL(&state_lock);
    if (!allow_restore && space_store.erase) {
        space_store.erase();
    }
}

void read_pico_sd_invalidate_space_cache(void) {
    portENTER_CRITICAL(&state_lock);
    allow_space_restore = false;
    mount_clean_resumed = false;
#if defined(FS_FAT16) && defined(FS_FAT32)
    mount_space_restored = false;
    mount_space_total = 0;
    mount_space_free = 0;
#endif
    void (*erase_fn)(void) = space_store.erase;
    portEXIT_CRITICAL(&state_lock);
    if (erase_fn) erase_fn();
}

bool read_pico_sd_save_space_checkpoint(void) {
    portENTER_CRITICAL(&state_lock);
    bool (*save_fn)(const read_pico_sd_space_cache_t *) = space_store.save;
    void (*erase_fn)(void) = space_store.erase;
    if (space_busy) space_cancel = true;
    portEXIT_CRITICAL(&state_lock);
    if (!save_fn) return false;

    for (unsigned i = 0; i < 20; ++i) {
        portENTER_CRITICAL(&state_lock);
        bool wait = space_busy || probe_state == 1;
        portEXIT_CRITICAL(&state_lock);
        if (!wait) break;
        vTaskDelay(pdMS_TO_TICKS(10));
    }

#if defined(FS_FAT16) && defined(FS_FAT32)
    portENTER_CRITICAL(&state_lock);
    FATFS *fs = mounted_fs;
    const sdmmc_card_t *expected_card = mounted_fs_card;
    uint64_t c_sig = mount_card_sig;
    bool ready = fs && expected_card && expected_card == card && c_sig &&
        cached_info.mounted && !suspended && !media_invalidated &&
        !space_busy && !health_busy && probe_state != 1;
    portEXIT_CRITICAL(&state_lock);
    if (!ready) {
        if (erase_fn) erase_fn();
        return false;
    }

    bool aborted = false;
    if (fat_lock_checked(fs, expected_card, false, 0, 0, 0, 0, &aborted) != ESP_OK) {
        if (erase_fn) erase_fn();
        return false;
    }
    uint64_t total = 0, avail = 0, fs_sig = 0;
    const uint16_t ss = fat_sector_size(fs);
    bool valid = !aborted && !fs->wflag &&
        (fs->fs_type == FS_FAT16 || fs->fs_type == FS_FAT32) &&
        fat_try_cached_space(fs, ss, &total, &avail) &&
        total <= (uint64_t)expected_card->csd.capacity * expected_card->csd.sector_size;
    read_pico_sd_space_cache_t cache = {0};
    if (valid) {
        const uint32_t entry_bytes = (fs->fs_type == FS_FAT32) ? 4u : 2u;
        LBA_t extra_sect = 0;
        if (fs->last_clst >= 2u && fs->last_clst < fs->n_fatent) {
            LBA_t sect = fs->fatbase + (LBA_t)(((uint64_t)fs->last_clst * entry_bytes) / ss);
            if (sect > fs->fatbase && sect < fs->fatbase + fs->fsize) extra_sect = sect;
        }
        valid = compute_fs_sig(expected_card, fs, extra_sect, &fs_sig);
        if (valid) {
            cache = (read_pico_sd_space_cache_t){
                .magic = READ_PICO_SD_SPACE_CACHE_MAGIC,
                .version = READ_PICO_SD_SPACE_CACHE_VERSION,
                .clean = 1u,
                .fs_type = fs->fs_type,
                .sector_size = ss,
                .csize = fs->csize,
                .card_sig = c_sig,
                .fs_sig = fs_sig,
                .capacity_bytes = (uint64_t)expected_card->csd.capacity * expected_card->csd.sector_size,
                .volbase = (uint64_t)fs->volbase,
                .fatbase = (uint64_t)fs->fatbase,
                .dirbase = (uint64_t)fs->dirbase,
                .database = (uint64_t)fs->database,
                .n_fatent = (uint64_t)fs->n_fatent,
                .fsize = (uint64_t)fs->fsize,
                .extra_fat_sector = (uint64_t)extra_sect,
                .free_clst = (uint64_t)fs->free_clst,
            };
        }
    }
    fat_unlock(fs);
    if (!valid) {
        if (erase_fn) erase_fn();
        return false;
    }
    return save_fn(&cache);
#else
    if (erase_fn) erase_fn();
    return false;
#endif
}

bool read_pico_sd_clean_resumed(uint64_t *out_card_sig) {
    portENTER_CRITICAL(&state_lock);
    bool resumed = cached_info.mounted && !suspended && !media_invalidated &&
        mount_clean_resumed && mount_card_sig != 0;
    uint64_t sig = resumed ? mount_card_sig : 0;
    portEXIT_CRITICAL(&state_lock);
    if (out_card_sig) *out_card_sig = sig;
    return resumed;
}

uint64_t read_pico_sd_card_sig(void) {
    portENTER_CRITICAL(&state_lock);
    uint64_t sig = (cached_info.mounted && !suspended && !media_invalidated) ? mount_card_sig : 0;
    portEXIT_CRITICAL(&state_lock);
    return sig;
}

uint32_t read_pico_sd_mount_seq(void) {
    portENTER_CRITICAL(&state_lock);
    uint32_t seq = mount_seq;
    portEXIT_CRITICAL(&state_lock);
    return seq;
}
