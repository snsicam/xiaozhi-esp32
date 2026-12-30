/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * microSD card management for Waveshare ESP32-P4-NANO-WIFI6-DB.
 * SDMMC slot 0 (CLK=43, CMD=44, D0=39, GPIO45 power enable, LDO_VO4 IO voltage),
 * FAT/VFS mount.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "sdmmc_cmd.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SD_MOUNT_POINT CONFIG_SD_CARD_MOUNT_POINT

esp_err_t sd_manager_init(void);
esp_err_t sd_manager_unmount(void);
bool sd_manager_is_mounted(void);
sdmmc_card_t *sd_manager_get_card(void);

/* Card capacity and FAT free space in bytes */
esp_err_t sd_manager_info(uint64_t *total_bytes, uint64_t *free_bytes);

/* POSIX file helpers under the mount point */
esp_err_t sd_manager_write_file(const char *path, const void *data, size_t len, bool append);
esp_err_t sd_manager_read_file(const char *path, void *buf, size_t buf_size, size_t *out_len);

/* JSON array of {"name":"...","size":N,"dir":bool} entries */
esp_err_t sd_manager_list_json(const char *path, char *out, size_t out_size);

#ifdef __cplusplus
}
#endif
