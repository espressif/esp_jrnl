/*
 * SPDX-FileCopyrightText: 2024-2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <sys/time.h>
#include <sys/unistd.h>
#include "unity.h"
#include "unity_fixture.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_vfs_jrnl_fat.h"
#include "esp_jrnl_internal.h"
#include "sdkconfig.h"
#include <errno.h>
#include "esp_crc.h"

static const char* TAG = "test_esp_jrnl_basic";
static esp_jrnl_handle_t s_jrnl_handle = JRNL_INVALID_HANDLE;
extern esp_jrnl_instance_t* s_jrnl_instance_ptrs[JRNL_MAX_HANDLES];

const char* s_basepath = "/spiflash";
const char* s_partlabel = "jrnl";

static uint8_t* s_buf_write = NULL;
static uint8_t* s_buf_read = NULL;

static esp_err_t test_mount_jrnl_err(bool format_if_mount_failed, bool force_fs_format, bool overwrite_existing,
                                    esp_jrnl_handle_t *handle)
{
    esp_vfs_fat_sdmmc_mount_config_t mount_config = {
            .format_if_mount_failed = format_if_mount_failed,
            .max_files = 5
    };

    esp_jrnl_config_t jrnl_config = {
            .overwrite_existing = overwrite_existing,
            .force_fs_format = force_fs_format,
            .replay_journal_after_mount = false,
            .store_size_sectors = 32
    };

    return esp_vfs_fat_spiflash_mount_jrnl(s_basepath, s_partlabel, &mount_config, &jrnl_config, handle);
}

static void test_mount_jrnl(bool format_if_mount_failed, bool force_fs_format, bool overwrite_existing)
{
    TEST_ESP_OK(test_mount_jrnl_err(format_if_mount_failed, force_fs_format, overwrite_existing, &s_jrnl_handle));
}

static void test_setup(void)
{
    ESP_LOGV(TAG, "test_setup: esp_vfs_fat_spiflash_mount_rw_wl_jrnl(%s, %s)", s_basepath, s_partlabel);
    test_mount_jrnl(true, true, true);
}

static void test_teardown(void)
{
    ESP_LOGV(TAG, "test_teardown: esp_vfs_fat_spiflash_unmount_rw_wl_jrnl(%s, handle=%ld", s_basepath, s_jrnl_handle);
    TEST_ESP_OK(esp_vfs_fat_spiflash_unmount_jrnl(&s_jrnl_handle, s_basepath));
}

static esp_err_t test_get_jrnl_master(const esp_jrnl_handle_t handle, esp_jrnl_master_t* jrnl_master)
{
    wl_handle_t wl_handle;
    TEST_ESP_OK(esp_jrnl_get_diskio_handle(handle, &wl_handle));
    TEST_ASSERT(wl_handle != WL_INVALID_HANDLE);
    size_t wlsectorsize = wl_sector_size(wl_handle);
    TEST_ASSERT(wlsectorsize > 0);
    size_t wlpartsize = wl_size(wl_handle);
    TEST_ASSERT(wlpartsize > 0);

    esp_err_t err = wl_read(wl_handle, wlpartsize-wlsectorsize, (void*)jrnl_master, sizeof(esp_jrnl_master_t));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "wl_read (test_get_jrnl_master) failed with 0x%08X", err);
    }

    return err;
}

static void test_memset_pattern(const uint8_t* pattern, const size_t pattern_size, uint8_t* out_buffer, const size_t out_buffer_size)
{
    assert(pattern_size < out_buffer_size);
    assert(pattern != NULL && out_buffer != NULL);

    for (uint8_t *offset = out_buffer; offset < (out_buffer+out_buffer_size-pattern_size); offset += pattern_size) {
        memcpy((void*)offset, (const void*)pattern, pattern_size);
    }
}

static void test_assert_jrnl_ready(void)
{
    TEST_ESP_OK(jrnl_check_handle(s_jrnl_handle, __func__));

    esp_jrnl_master_t jrnl_master;
    TEST_ESP_OK(test_get_jrnl_master(s_jrnl_handle, &jrnl_master));
    TEST_ASSERT(jrnl_master.jrnl_magic_mark == JRNL_STORE_MARKER);
    TEST_ASSERT(jrnl_master.status == ESP_JRNL_STATUS_TRANS_READY);
}

/* Start/cancel an empty transaction: fails if mount left the store in FS_DIRECT. */
static void test_jrnl_empty_transaction(void)
{
    TEST_ESP_OK(esp_jrnl_start(s_jrnl_handle));
    TEST_ESP_OK(esp_jrnl_stop(s_jrnl_handle, false));
    test_assert_jrnl_ready();
}

/* Direct-write the FAT boot sector so the next f_mount fails, journal store left intact. */
static void test_destroy_filesystem(void)
{
    TEST_ESP_OK(esp_jrnl_set_direct_io(s_jrnl_handle, true));

    esp_jrnl_instance_t* inst_ptr = s_jrnl_instance_ptrs[s_jrnl_handle];
    TEST_ASSERT_NOT_NULL(inst_ptr);
    size_t sector_size = inst_ptr->master.volume.disk_sector_size;
    TEST_ASSERT(sector_size > 0);

    uint8_t *zeros = (uint8_t*)calloc(1, sector_size);
    TEST_ASSERT_NOT_NULL(zeros);
    TEST_ESP_OK(esp_jrnl_write(s_jrnl_handle, zeros, 0, 1));
    free(zeros);

    TEST_ESP_OK(esp_jrnl_set_direct_io(s_jrnl_handle, false));
}


TEST_GROUP(jrnl_basic);

TEST_SETUP(jrnl_basic)
{
    s_buf_write = NULL;
    s_buf_read = NULL;
}

TEST_TEAR_DOWN(jrnl_basic)
{
    free(s_buf_write);
    free(s_buf_read);

    if (s_jrnl_handle != JRNL_INVALID_HANDLE) {
        test_teardown();
    }
}

TEST(jrnl_basic, jrnl_creation)
{
    esp_vfs_fat_sdmmc_mount_config_t mount_config = {
            .format_if_mount_failed = true,
            .max_files = 5
    };

    esp_jrnl_config_t jrnl_config = ESP_JRNL_DEFAULT_CONFIG();
    jrnl_config.overwrite_existing = true;
    jrnl_config.replay_journal_after_mount = false;

    //mount journaling component to FATFS partition (wear-levelled, mount creates a new jrnl_master record and stores it on the disk)
    TEST_ESP_OK(esp_vfs_fat_spiflash_mount_jrnl(s_basepath, s_partlabel, &mount_config, &jrnl_config, &s_jrnl_handle));
    TEST_ESP_OK(jrnl_check_handle(s_jrnl_handle, __func__));

    const esp_partition_t *jrnl_partition = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_FAT, s_partlabel);
    TEST_ASSERT_NOT_NULL(jrnl_partition);

    //read jrnl master record and check all the values for fresh jrnl_master instance
    wl_handle_t wl_handle;
    TEST_ESP_OK(esp_jrnl_get_diskio_handle(s_jrnl_handle, &wl_handle));
    TEST_ASSERT(wl_handle != WL_INVALID_HANDLE);

    size_t wlsectorsize = wl_sector_size(wl_handle);
    TEST_ASSERT(wlsectorsize > 0);
    size_t wlpartsize = wl_size(wl_handle);
    TEST_ASSERT(wlpartsize > 0 && wlpartsize <= jrnl_partition->size);
    size_t wlsectorcount = wlpartsize/wlsectorsize;
    ESP_LOGV(TAG, "target partition size: %lu, wl sector size: %u, wl partition size: %u, wl sector count: %u", jrnl_partition->size, wlsectorsize, wlpartsize, wlsectorcount);

    //jrnl master is stored in the last sector of available area within WL partition
    esp_jrnl_master_t jrnl_master;
    TEST_ESP_OK(wl_read(wl_handle, wlpartsize-wlsectorsize, (void*)&jrnl_master, sizeof(esp_jrnl_master_t)));

#ifdef CONFIG_ESP_JRNL_DEBUG_PRINT
    print_jrnl_master(&jrnl_master);
#endif

    //check all important properties stored on the disk
    TEST_ASSERT(jrnl_master.jrnl_magic_mark == JRNL_STORE_MARKER);
    TEST_ASSERT(jrnl_master.store_size_sectors == jrnl_config.store_size_sectors);
    TEST_ASSERT(jrnl_master.store_volume_offset_sector == wlsectorcount - jrnl_config.store_size_sectors);
    TEST_ASSERT(jrnl_master.next_free_sector == 0);
    TEST_ASSERT(jrnl_master.status == ESP_JRNL_STATUS_TRANS_READY);
    TEST_ASSERT(jrnl_master.volume.volume_size == wlpartsize);
    TEST_ASSERT(jrnl_master.volume.disk_sector_size == wlsectorsize);

    //verify calculated FS space (FS = WL - JRNL)
    size_t ff_sector_count;
    TEST_ESP_OK(esp_jrnl_get_sector_count(s_jrnl_handle, &ff_sector_count));
    TEST_ASSERT(ff_sector_count == jrnl_master.store_volume_offset_sector);

    TEST_ESP_OK(esp_vfs_fat_spiflash_unmount_jrnl(&s_jrnl_handle, s_basepath));
    TEST_ASSERT(s_jrnl_handle == JRNL_INVALID_HANDLE);
}

TEST(jrnl_basic, internal_reads_writes)
{
    test_setup();

    esp_jrnl_master_t jrnl_master;
    TEST_ESP_OK(test_get_jrnl_master(s_jrnl_handle, &jrnl_master));

    esp_jrnl_instance_t* inst_ptr = s_jrnl_instance_ptrs[s_jrnl_handle];
    TEST_ASSERT_NOT_NULL(inst_ptr);

    TEST_ASSERT(jrnl_get_target_disk_sector(inst_ptr, 1) == jrnl_master.store_volume_offset_sector + 1);

    //test jrnl_erase_range_raw, jrnl_write_raw and jrnl_write_internal
    size_t sector_size = inst_ptr->master.volume.disk_sector_size;
    TEST_ASSERT(sector_size > 0);
    s_buf_write = malloc(sector_size);
    TEST_ASSERT(s_buf_write);
    memset(s_buf_write, 0xAA, sector_size);
    TEST_ESP_OK(jrnl_write_internal(inst_ptr, s_buf_write, 0, 1));

    s_buf_read = (uint8_t*)calloc(1, sector_size);
    TEST_ASSERT(s_buf_read);
    TEST_ESP_OK(jrnl_read_internal(inst_ptr, s_buf_read, 0, 1));

    TEST_ASSERT(memcmp(s_buf_read, s_buf_write, sector_size) == 0);

    test_teardown();
}

TEST(jrnl_basic, reset_master)
{
    test_setup();

    esp_jrnl_master_t jrnl_master;
    TEST_ESP_OK(test_get_jrnl_master(s_jrnl_handle, &jrnl_master));

    esp_jrnl_instance_t* inst_ptr = s_jrnl_instance_ptrs[s_jrnl_handle];
    TEST_ASSERT_NOT_NULL(inst_ptr);

    //modify master record data
    jrnl_master.status = ESP_JRNL_STATUS_TRANS_OPEN;
    jrnl_master.next_free_sector = 0xFFFFFFFF;
    jrnl_master.jrnl_magic_mark = 0xFFFFFFFF;
    TEST_ESP_OK(jrnl_write_internal(inst_ptr, (const uint8_t*)&jrnl_master, jrnl_master.store_size_sectors - 1, 1));

    //reset the record and verify
    TEST_ESP_OK(jrnl_reset_master(inst_ptr, false));
    memset((void*)&jrnl_master, 0, sizeof(esp_jrnl_master_t));
    TEST_ESP_OK(test_get_jrnl_master(s_jrnl_handle, &jrnl_master));

    TEST_ASSERT(jrnl_master.jrnl_magic_mark == JRNL_STORE_MARKER);
    TEST_ASSERT(jrnl_master.next_free_sector == 0);
    TEST_ASSERT(jrnl_master.status == ESP_JRNL_STATUS_TRANS_READY);

    TEST_ESP_OK(jrnl_reset_master(inst_ptr, true));
    memset((void*)&jrnl_master, 0, sizeof(esp_jrnl_master_t));
    TEST_ESP_OK(test_get_jrnl_master(s_jrnl_handle, &jrnl_master));

    TEST_ASSERT(jrnl_master.jrnl_magic_mark == JRNL_STORE_MARKER);
    TEST_ASSERT(jrnl_master.next_free_sector == 0);
    TEST_ASSERT(jrnl_master.status == ESP_JRNL_STATUS_FS_INIT);

    test_teardown();
}

TEST(jrnl_basic, jrnl_start)
{
    test_setup();

    //open transaction
    TEST_ESP_OK(esp_jrnl_start(s_jrnl_handle));

    esp_jrnl_master_t jrnl_master;
    TEST_ESP_OK(test_get_jrnl_master(s_jrnl_handle, &jrnl_master));
    TEST_ASSERT(jrnl_master.status == ESP_JRNL_STATUS_TRANS_OPEN);

    //can't run multiple transactions
    TEST_ASSERT(esp_jrnl_start(s_jrnl_handle) == ESP_ERR_INVALID_STATE);

    test_teardown();
}

TEST(jrnl_basic, jrnl_mount_unmount)
{
    test_mount_jrnl(true, true, true);
    test_assert_jrnl_ready();
    TEST_ESP_OK(esp_vfs_fat_spiflash_unmount_jrnl(&s_jrnl_handle, s_basepath));
    TEST_ASSERT(s_jrnl_handle == JRNL_INVALID_HANDLE);

    /* Remount the same path with the existing journal/FS; do not format or overwrite. */
    test_mount_jrnl(false, false, false);
    test_assert_jrnl_ready();

    esp_jrnl_instance_t* inst_ptr = s_jrnl_instance_ptrs[s_jrnl_handle];
    TEST_ASSERT_NOT_NULL(inst_ptr);
    size_t sector_size = inst_ptr->master.volume.disk_sector_size;
    TEST_ASSERT(sector_size > 0);

    s_buf_write = (uint8_t*)calloc(1, sector_size);
    TEST_ASSERT(s_buf_write);
    s_buf_read = (uint8_t*)calloc(1, sector_size);
    TEST_ASSERT(s_buf_read);

    const uint8_t buff_pattern[] = "ABCDEFGHABCDEFGH";
    size_t test_target_sector = 12;
    test_memset_pattern(buff_pattern, sizeof(buff_pattern), s_buf_write, sector_size);

    /* Seed a distinct committed baseline so read-your-writes cannot pass on stale flash
     * left behind by an earlier run. */
    memset(s_buf_read, 0x55, sector_size);
    TEST_ESP_OK(esp_jrnl_start(s_jrnl_handle));
    TEST_ESP_OK(esp_jrnl_write(s_jrnl_handle, s_buf_read, test_target_sector, 1));
    TEST_ESP_OK(esp_jrnl_stop(s_jrnl_handle, true));

    /* Read-your-writes: uncommitted data is visible before commit and disappears on cancel. */
    TEST_ESP_OK(esp_jrnl_start(s_jrnl_handle));
    TEST_ESP_OK(esp_jrnl_write(s_jrnl_handle, s_buf_write, test_target_sector, 1));
    memset(s_buf_read, 0, sector_size);
    TEST_ESP_OK(esp_jrnl_read(s_jrnl_handle, test_target_sector, s_buf_read, 1));
    TEST_ASSERT(memcmp(s_buf_read, s_buf_write, sector_size) == 0);
    TEST_ESP_OK(esp_jrnl_stop(s_jrnl_handle, false));
    memset(s_buf_read, 0, sector_size);
    TEST_ESP_OK(esp_jrnl_read(s_jrnl_handle, test_target_sector, s_buf_read, 1));
    TEST_ASSERT_EACH_EQUAL_HEX8(0x55, s_buf_read, sector_size);
    test_assert_jrnl_ready();

    /* Commit persists the write to the bottom volume. */
    TEST_ESP_OK(esp_jrnl_start(s_jrnl_handle));
    TEST_ESP_OK(esp_jrnl_write(s_jrnl_handle, s_buf_write, test_target_sector, 1));
    memset(s_buf_read, 0, sector_size);
    TEST_ESP_OK(esp_jrnl_read(s_jrnl_handle, test_target_sector, s_buf_read, 1));
    TEST_ASSERT(memcmp(s_buf_read, s_buf_write, sector_size) == 0);
    TEST_ESP_OK(esp_jrnl_stop(s_jrnl_handle, true));
    memset(s_buf_read, 0, sector_size);
    TEST_ESP_OK(esp_jrnl_read(s_jrnl_handle, test_target_sector, s_buf_read, 1));
    TEST_ASSERT(memcmp(s_buf_read, s_buf_write, sector_size) == 0);
    test_assert_jrnl_ready();

    TEST_ESP_OK(esp_vfs_fat_spiflash_unmount_jrnl(&s_jrnl_handle, s_basepath));
    TEST_ASSERT(s_jrnl_handle == JRNL_INVALID_HANDLE);
}

TEST(jrnl_basic, jrnl_force_fs_format)
{
    test_mount_jrnl(false, true, true);
    test_assert_jrnl_ready();
    test_jrnl_empty_transaction();
    test_teardown();

    /* force_fs_format reformats the volume and must leave the journal trans-ready, not FS_DIRECT. */
    test_mount_jrnl(false, true, false);
    test_assert_jrnl_ready();
    test_jrnl_empty_transaction();
    test_teardown();
}

TEST(jrnl_basic, jrnl_format_if_mount_failed)
{
    test_mount_jrnl(true, true, true);
    test_destroy_filesystem();
    test_teardown();

    /* f_mount fails; format_if_mount_failed formats via direct I/O and restores TRANS_READY. */
    test_mount_jrnl(true, false, false);
    test_assert_jrnl_ready();
    test_jrnl_empty_transaction();
    test_teardown();
}

TEST(jrnl_basic, jrnl_format_disabled_fails)
{
    test_mount_jrnl(true, true, true);
    test_destroy_filesystem();
    test_teardown();

    esp_jrnl_handle_t failed_handle = JRNL_INVALID_HANDLE;
    TEST_ASSERT(test_mount_jrnl_err(false, false, false, &failed_handle) == ESP_FAIL);
    TEST_ASSERT(failed_handle == JRNL_INVALID_HANDLE);
    TEST_ASSERT(s_jrnl_handle == JRNL_INVALID_HANDLE);
}

TEST(jrnl_basic, direct_read_write)
{
    test_setup();

    esp_jrnl_instance_t* inst_ptr = s_jrnl_instance_ptrs[s_jrnl_handle];
    TEST_ASSERT_NOT_NULL(inst_ptr);

    //set INIT status to get direct read/write access to the target disk
    esp_jrnl_master_t jrnl_master;
    TEST_ESP_OK(jrnl_reset_master(inst_ptr, true));
    TEST_ESP_OK(test_get_jrnl_master(s_jrnl_handle, &jrnl_master));
    TEST_ASSERT(jrnl_master.status == ESP_JRNL_STATUS_FS_INIT);

    //write data to desired sector
    size_t sector_size = inst_ptr->master.volume.disk_sector_size;
    TEST_ASSERT(sector_size > 0);
    s_buf_write = (uint8_t*)calloc(1, sector_size);
    TEST_ASSERT(s_buf_write);

    const uint8_t buff[] = "ABCDEFGHABCDEFGH";
    test_memset_pattern(buff, sizeof(buff), s_buf_write, sector_size);
    size_t test_target_sector = 15;

    TEST_ESP_OK(esp_jrnl_write(s_jrnl_handle, s_buf_write, test_target_sector, 1));

    //read data back from the disk
    s_buf_read = (uint8_t*)calloc(1, sector_size);
    TEST_ASSERT(s_buf_read);
    TEST_ESP_OK(esp_jrnl_read(s_jrnl_handle, test_target_sector, s_buf_read, 1));

    //match
    TEST_ASSERT(memcmp(s_buf_read, s_buf_write, sector_size) == 0);

    test_teardown();
}

TEST(jrnl_basic, jrnl_start_write)
{
    test_setup();

    //start journaling transaction
    TEST_ESP_OK(esp_jrnl_start(s_jrnl_handle));

    //prepare testing data
    esp_jrnl_instance_t* inst_ptr = s_jrnl_instance_ptrs[s_jrnl_handle];
    TEST_ASSERT_NOT_NULL(inst_ptr);

    esp_jrnl_master_t jrnl_master;
    TEST_ESP_OK(test_get_jrnl_master(s_jrnl_handle, &jrnl_master));

    size_t sector_size = inst_ptr->master.volume.disk_sector_size;
    TEST_ASSERT(sector_size > 0);

    s_buf_write = (uint8_t*)calloc(1, sector_size);
    TEST_ASSERT(s_buf_write);

    //write data (2 sector in jrnl store: header + data)
    const uint8_t buff_pattern[] = "ABCDEFGHABCDEFGH";
    size_t test_target_sector = 20;
    test_memset_pattern(buff_pattern, sizeof(buff_pattern), s_buf_write, sector_size);
    TEST_ESP_OK(esp_jrnl_write(s_jrnl_handle, s_buf_write, test_target_sector, 1));

    //check written header
    size_t jrnl_sector_header = 0;
    size_t jrnl_sector_data = 1;

    s_buf_read = (uint8_t*)calloc(1, sector_size);
    TEST_ASSERT(s_buf_read);
    TEST_ESP_OK(jrnl_read_internal(inst_ptr, s_buf_read, jrnl_sector_header, 1));
    esp_jrnl_operation_t *oper_header = (esp_jrnl_operation_t*)s_buf_read;

    TEST_ASSERT(oper_header->header.target_sector == test_target_sector);
    TEST_ASSERT(oper_header->header.sector_count == 1);
    TEST_ASSERT(oper_header->header.crc32_data == esp_crc32_le(UINT32_MAX, s_buf_write, sector_size));
    TEST_ASSERT(oper_header->crc32_header == esp_crc32_le(UINT32_MAX, (uint8_t *) s_buf_read, sizeof(esp_jrnl_oper_header_t)));

    //check written data
    TEST_ESP_OK(jrnl_read_internal(inst_ptr, s_buf_read, jrnl_sector_data, 1));
    TEST_ASSERT(memcmp(s_buf_read, s_buf_write, sector_size) == 0);

    //check jrnl master is properly updated
    TEST_ESP_OK(test_get_jrnl_master(s_jrnl_handle, &jrnl_master));
    TEST_ASSERT(inst_ptr->master.next_free_sector == 2);

    test_teardown();
}

TEST(jrnl_basic, jrnl_stop_replay)
{
    test_setup();

    //start journaling transaction
    TEST_ESP_OK(esp_jrnl_start(s_jrnl_handle));

    //prepare testing data
    esp_jrnl_instance_t* inst_ptr = s_jrnl_instance_ptrs[s_jrnl_handle];
    TEST_ASSERT_NOT_NULL(inst_ptr);

    esp_jrnl_master_t jrnl_master;
    TEST_ESP_OK(test_get_jrnl_master(s_jrnl_handle, &jrnl_master));

    size_t sector_size = inst_ptr->master.volume.disk_sector_size;
    TEST_ASSERT(sector_size > 0);

    s_buf_write = (uint8_t*)calloc(1, sector_size);
    TEST_ASSERT(s_buf_write);

    //write data (2 sectors in jrnl store: header + data)
    const uint8_t buff_pattern[] = "ABCDEFGHABCDEFGH";
    size_t test_target_sector = 8;
    test_memset_pattern(buff_pattern, sizeof(buff_pattern), s_buf_write, sector_size);
    TEST_ESP_OK(esp_jrnl_write(s_jrnl_handle, s_buf_write, test_target_sector, 1));

    //1. test transaction CANCEL (no data written to the target, jrnl store gets reset)
    TEST_ESP_OK(esp_jrnl_stop(s_jrnl_handle, false));

    memset((void*)&jrnl_master, 0, sizeof(esp_jrnl_master_t));
    TEST_ESP_OK(test_get_jrnl_master(s_jrnl_handle, &jrnl_master));

    TEST_ASSERT(jrnl_master.jrnl_magic_mark == JRNL_STORE_MARKER);
    TEST_ASSERT(jrnl_master.next_free_sector == 0);
    TEST_ASSERT(jrnl_master.status == ESP_JRNL_STATUS_TRANS_READY);

    //check target disk sector (must be untouched)
    s_buf_read = (uint8_t*)calloc(1, sector_size);
    TEST_ASSERT(s_buf_read);
    TEST_ESP_OK(esp_jrnl_read(s_jrnl_handle, test_target_sector, s_buf_read, 1));
    TEST_ASSERT(memcmp(s_buf_read, s_buf_write, sector_size) != 0);

    //2. test transaction COMMIT (jrnl_replay)
    test_target_sector = 10;
    TEST_ESP_OK(esp_jrnl_start(s_jrnl_handle));
    TEST_ESP_OK(esp_jrnl_write(s_jrnl_handle, s_buf_write, test_target_sector, 1));
    TEST_ESP_OK(esp_jrnl_stop(s_jrnl_handle, true));
    memset(s_buf_read, 0, sector_size);
    TEST_ESP_OK(esp_jrnl_read(s_jrnl_handle, test_target_sector, s_buf_read, 1));

    //journaled data must be applied to the target sector
    TEST_ASSERT(memcmp(s_buf_read, s_buf_write, sector_size) == 0);

    //either way the jrml master must be reset
    memset((void*)&jrnl_master, 0, sizeof(esp_jrnl_master_t));
    TEST_ESP_OK(test_get_jrnl_master(s_jrnl_handle, &jrnl_master));
    TEST_ASSERT(jrnl_master.jrnl_magic_mark == JRNL_STORE_MARKER);
    TEST_ASSERT(jrnl_master.next_free_sector == 0);
    TEST_ASSERT(jrnl_master.status == ESP_JRNL_STATUS_TRANS_READY);

    test_teardown();
}

TEST(jrnl_basic, jrnl_torn_master_mounts)
{
    test_setup();

    wl_handle_t wl_handle;
    TEST_ESP_OK(esp_jrnl_get_diskio_handle(s_jrnl_handle, &wl_handle));
    const size_t sector_size = wl_sector_size(wl_handle);
    const size_t part_size = wl_size(wl_handle);
    TEST_ASSERT(sector_size > sizeof(esp_jrnl_master_t) + sizeof(uint32_t));

    uint8_t *sector = calloc(1, sector_size);
    TEST_ASSERT_NOT_NULL(sector);
    TEST_ESP_OK(wl_read(wl_handle, part_size - sector_size, sector, sector_size));

    esp_jrnl_master_t master;
    memcpy(&master, sector, sizeof(master));
    TEST_ASSERT_EQUAL_UINT32(JRNL_STORE_FORMAT_VERSION, master.format_version);
    uint32_t crc = 0;
    memcpy(&crc, sector + sizeof(master), sizeof(crc));
    TEST_ASSERT_EQUAL_UINT32(esp_crc32_le(UINT32_MAX, (const uint8_t *)&master, sizeof(master)), crc);

    /* Magic plus an erased tail: the program of the master sector was cut. */
    memset(sector, 0xFF, sector_size);
    const uint32_t magic = JRNL_STORE_MARKER;
    memcpy(sector, &magic, sizeof(magic));
    TEST_ESP_OK(wl_erase_range(wl_handle, part_size - sector_size, sector_size));
    TEST_ESP_OK(wl_write(wl_handle, part_size - sector_size, sector, sector_size));
    free(sector);

    TEST_ESP_OK(esp_vfs_fat_spiflash_unmount_jrnl(&s_jrnl_handle, s_basepath));
    test_mount_jrnl(false, false, false);
    test_assert_jrnl_ready();

    /* A finished record for a different sector size must still fail the mount. */
    TEST_ESP_OK(esp_jrnl_get_diskio_handle(s_jrnl_handle, &wl_handle));
    sector = calloc(1, sector_size);
    TEST_ASSERT_NOT_NULL(sector);
    TEST_ESP_OK(wl_read(wl_handle, part_size - sector_size, sector, sector_size));
    memcpy(&master, sector, sizeof(master));
    master.format_version = 2;
    master.volume.disk_sector_size = (master.volume.disk_sector_size == 512) ? 1024 : 512;
    memset(sector, 0, sector_size);
    memcpy(sector, &master, sizeof(master));
    TEST_ESP_OK(wl_erase_range(wl_handle, part_size - sector_size, sector_size));
    TEST_ESP_OK(wl_write(wl_handle, part_size - sector_size, sector, sector_size));
    free(sector);

    TEST_ESP_OK(esp_vfs_fat_spiflash_unmount_jrnl(&s_jrnl_handle, s_basepath));
    esp_jrnl_handle_t rejected = JRNL_INVALID_HANDLE;
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_STATE, test_mount_jrnl_err(false, false, false, &rejected));

    test_setup();
    test_teardown();
}

TEST(jrnl_basic, jrnl_read_last_filesystem_sector)
{
    test_setup();

    esp_jrnl_instance_t* inst_ptr = s_jrnl_instance_ptrs[s_jrnl_handle];
    TEST_ASSERT_NOT_NULL(inst_ptr);
    size_t sector_size = inst_ptr->master.volume.disk_sector_size;
    TEST_ASSERT(sector_size > 0);
    TEST_ASSERT(inst_ptr->master.store_volume_offset_sector >= 2);

    s_buf_write = (uint8_t*)calloc(1, sector_size);
    s_buf_read = (uint8_t*)calloc(2, sector_size);
    TEST_ASSERT_NOT_NULL(s_buf_write);
    TEST_ASSERT_NOT_NULL(s_buf_read);

    const uint32_t store_offset = (uint32_t)inst_ptr->master.store_volume_offset_sector;
    const uint32_t last_fs_sector = store_offset - 1;

    memset(s_buf_write, 0xA5, sector_size);
    TEST_ESP_OK(esp_jrnl_start(s_jrnl_handle));
    TEST_ESP_OK(esp_jrnl_write(s_jrnl_handle, s_buf_write, last_fs_sector, 1));
    TEST_ESP_OK(esp_jrnl_stop(s_jrnl_handle, true));

    /* Last sector (single and multi-sector ending at store boundary) must succeed. */
    TEST_ESP_OK(esp_jrnl_read(s_jrnl_handle, last_fs_sector, s_buf_read, 1));
    TEST_ASSERT_EACH_EQUAL_HEX8(0xA5, s_buf_read, sector_size);

    memset(s_buf_read, 0, 2 * sector_size);
    TEST_ESP_OK(esp_jrnl_read(s_jrnl_handle, last_fs_sector - 1, s_buf_read, 2));
    TEST_ASSERT_EACH_EQUAL_HEX8(0xA5, s_buf_read + sector_size, sector_size);

    /* Crossing into the store, starting at the store, 32-bit wrap, and zero count fail. */
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_SIZE,
                      esp_jrnl_read(s_jrnl_handle, last_fs_sector, s_buf_read, 2));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_SIZE,
                      esp_jrnl_read(s_jrnl_handle, store_offset, s_buf_read, 1));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_SIZE,
                      esp_jrnl_read(s_jrnl_handle, UINT32_MAX, s_buf_read, 2));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG,
                      esp_jrnl_read(s_jrnl_handle, last_fs_sector, s_buf_read, 0));

    test_teardown();
}

TEST_GROUP_RUNNER(fs_journaling_basic)
{
    RUN_TEST_CASE(jrnl_basic, jrnl_creation);
    RUN_TEST_CASE(jrnl_basic, internal_reads_writes);
    RUN_TEST_CASE(jrnl_basic, reset_master);
    RUN_TEST_CASE(jrnl_basic, jrnl_start);
    RUN_TEST_CASE(jrnl_basic, jrnl_mount_unmount);
    RUN_TEST_CASE(jrnl_basic, jrnl_force_fs_format);
    RUN_TEST_CASE(jrnl_basic, jrnl_format_if_mount_failed);
    RUN_TEST_CASE(jrnl_basic, jrnl_format_disabled_fails);
    RUN_TEST_CASE(jrnl_basic, direct_read_write);
    RUN_TEST_CASE(jrnl_basic, jrnl_start_write);
    RUN_TEST_CASE(jrnl_basic, jrnl_stop_replay);
    RUN_TEST_CASE(jrnl_basic, jrnl_torn_master_mounts);
    RUN_TEST_CASE(jrnl_basic, jrnl_read_last_filesystem_sector);
}

void app_main(void)
{
    UNITY_MAIN(fs_journaling_basic);
}
