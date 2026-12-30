/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Waveshare ESP32-P4-NANO-WIFI6-DB microSD card:
 *   - SDMMC slot 0: CLK=GPIO43, CMD=GPIO44, D0..D3=GPIO39..42
 *   - Card power:   GPIO45 (SD_VDD_EN, active low) + on-chip LDO channel 4 (IO voltage)
 *   - No card-detect pin on this board; mount is retried periodically when absent.
 *   - SDIO slot 1 (GPIO14-19) is used by the ESP32-C5 WiFi companion.
 *
 * Default bus width is 4-bit (board native); camera XCLK defaults to GPIO2
 * (CONFIG_CAMERA_XCLK_PIN) so GPIO40 (SD_D1) is free for the SD bus.
 */

#include <dirent.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <sys/unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_check.h"
#include "driver/gpio.h"
#include "driver/sdmmc_host.h"
#include "sd_pwr_ctrl_by_on_chip_ldo.h"
#include "esp_vfs_fat.h"
#include "esp_idf_version.h"
#include "sdkconfig.h"
#include "sd_manager.h"

static const char *TAG = "sd_manager";

/* ESP32-P4 has one SDMMC host controller shared by SD card (slot 0) and
 * ESP-Hosted SDIO WiFi (slot 1). From IDF v6.0 ESP-Hosted owns the controller
 * creation/deletion, so the SD card must not initialize/delete the controller
 * (same pattern as esp_hosted's examples/host_sdcard_with_hosted); slot 0 is
 * still added/removed by esp_vfs_fat_sdmmc_mount() via the default deinit_p. */
#if CONFIG_ESP_HOSTED_SDIO_HOST_INTERFACE && (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0))
#define SD_HOST_SHARED_WITH_ESP_HOSTED 1
static esp_err_t sd_host_init_dummy(void)
{
    return ESP_OK;
}
static esp_err_t sd_host_deinit_dummy(void)
{
    return ESP_OK;
}
#else
#define SD_HOST_SHARED_WITH_ESP_HOSTED 0
#endif

#define SD_VDD_EN_PIN       GPIO_NUM_45
#define SD_VDD_EN_ACTIVE    0               /* low enables card power */
#define SD_LDO_CHAN         4
#define SD_CLK_PIN          GPIO_NUM_43
#define SD_CMD_PIN          GPIO_NUM_44
#define SD_D0_PIN           GPIO_NUM_39
#define SD_D1_PIN           GPIO_NUM_40
#define SD_D2_PIN           GPIO_NUM_41
#define SD_D3_PIN           GPIO_NUM_42

#if CONFIG_SD_CARD_BUS_WIDTH_4
#define SD_BUS_WIDTH        4
#else
#define SD_BUS_WIDTH        1
#endif

static sdmmc_card_t *s_card;
static sd_pwr_ctrl_handle_t s_pwr_ctrl;
static SemaphoreHandle_t s_lock;
static bool s_mounted;

static esp_err_t sd_manager_power_on(void)
{
    /* GPIO45 is configured once in sd_manager_init(); re-running gpio_config()
     * here would emit "conflict found for GPIO[45]" on every mount retry. */
    ESP_RETURN_ON_ERROR(gpio_set_level(SD_VDD_EN_PIN, SD_VDD_EN_ACTIVE),
                        TAG, "SD_VDD_EN power-on failed");
    /* Allow card VDD to settle before CMD0/CMD8 (matches the esp_hosted example) */
    vTaskDelay(pdMS_TO_TICKS(100));
    return ESP_OK;
}

static void sd_manager_power_off(void)
{
    gpio_set_level(SD_VDD_EN_PIN, !SD_VDD_EN_ACTIVE);
}

static void sd_manager_cleanup(void)
{
    sd_manager_power_off();
}

static esp_err_t sd_manager_mount(void)
{
    esp_err_t ret;

    /* GPIO45 must enable card power before LDO4/SDMMC initialization */
    ret = sd_manager_power_on();
    if (ret != ESP_OK) {
        return ret;
    }

    if (s_pwr_ctrl == NULL) {
        sd_pwr_ctrl_ldo_config_t ldo_cfg = { .ldo_chan_id = SD_LDO_CHAN };
        ret = sd_pwr_ctrl_new_on_chip_ldo(&ldo_cfg, &s_pwr_ctrl);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "LDO%d power ctrl init failed: %s", SD_LDO_CHAN, esp_err_to_name(ret));
            sd_manager_power_off();
            return ret;
        }
    }

    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.slot = SDMMC_HOST_SLOT_0;
    host.max_freq_khz = (SD_BUS_WIDTH == 4) ? SDMMC_FREQ_HIGHSPEED : SDMMC_FREQ_DEFAULT;
    host.pwr_ctrl_handle = s_pwr_ctrl;
#if SD_HOST_SHARED_WITH_ESP_HOSTED
    /* Only controller creation/deletion belongs to ESP-Hosted; keep the default
     * deinit_p (sdmmc_host_deinit_slot) so failed mount retries release slot 0. */
    host.init = &sd_host_init_dummy;
    host.deinit = &sd_host_deinit_dummy;
#endif

    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    slot.width = SD_BUS_WIDTH;
    slot.clk = SD_CLK_PIN;
    slot.cmd = SD_CMD_PIN;
    slot.d0 = SD_D0_PIN;
    if (SD_BUS_WIDTH == 4) {
        slot.d1 = SD_D1_PIN;
        slot.d2 = SD_D2_PIN;
        slot.d3 = SD_D3_PIN;
    }
    slot.cd = SDMMC_SLOT_NO_CD;
    slot.wp = SDMMC_SLOT_NO_WP;
    slot.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

    esp_vfs_fat_sdmmc_mount_config_t mount_cfg = {
#ifdef CONFIG_SD_CARD_FORMAT_IF_MOUNT_FAILED
        .format_if_mount_failed = true,
#else
        .format_if_mount_failed = false,
#endif
        .max_files = 5,
        .allocation_unit_size = 64 * 1024,
    };

    ret = esp_vfs_fat_sdmmc_mount(SD_MOUNT_POINT, &host, &slot, &mount_cfg, &s_card);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "SD mount failed (%s, err=%s)", SD_MOUNT_POINT, esp_err_to_name(ret));
        if (ret == ESP_ERR_INVALID_STATE) {
            /* 0x103 from esp_vfs_fat_sdmmc_sdcard_init usually means SDMMC slot 0
             * is still registered ("slot is not available"). Force-release it so
             * the next hotplug retry starts from a clean state. */
            sdmmc_host_deinit_slot(SDMMC_HOST_SLOT_0);
        }
        sd_manager_cleanup();
        return ret;
    }

    s_mounted = true;
    sdmmc_card_print_info(stdout, s_card);
    ESP_LOGI(TAG, "SD mounted at %s (%d-bit, %lu kHz)",
             SD_MOUNT_POINT, SD_BUS_WIDTH, (unsigned long)s_card->host.max_freq_khz);

    /* Simple read/write sanity check */
    const char *test_path = SD_MOUNT_POINT "/.sd_selftest";
    const char *test_data = "esp32p4-sd-ok\n";
    char readback[32] = { 0 };
    size_t read_len = 0;
    if (sd_manager_write_file(test_path, test_data, strlen(test_data), false) == ESP_OK &&
        sd_manager_read_file(test_path, readback, sizeof(readback) - 1, &read_len) == ESP_OK &&
        strcmp(readback, test_data) == 0) {
        ESP_LOGI(TAG, "SD read/write self-test OK");
    } else {
        ESP_LOGW(TAG, "SD read/write self-test FAILED");
    }
    unlink(test_path);

    return ESP_OK;
}

esp_err_t sd_manager_unmount(void)
{
    if (!s_mounted) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_card != NULL) {
        esp_vfs_fat_sdcard_unmount(SD_MOUNT_POINT, s_card);
        s_card = NULL;
    }
    s_mounted = false;
    sd_manager_cleanup();
    if (s_pwr_ctrl != NULL) {
        sd_pwr_ctrl_del_on_chip_ldo(s_pwr_ctrl);
        s_pwr_ctrl = NULL;
    }
    ESP_LOGI(TAG, "SD unmounted");
    return ESP_OK;
}

static void sd_monitor_task(void *arg)
{
    /* No CD pin on this board: power-cycle and retry with backoff so a missing
     * card does not continually reset SDMMC slot 0 shared with ESP-Hosted. */
    int retry_ms = CONFIG_SD_CARD_HOTPLUG_CHECK_MS;
    const int max_retry_ms = 10000;

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(retry_ms));
        if (s_mounted) {
            continue;
        }
        xSemaphoreTake(s_lock, portMAX_DELAY);
        if (!s_mounted) {
            esp_err_t err = sd_manager_mount();
            if (err == ESP_OK || err == ESP_ERR_INVALID_STATE) {
                /* Retry promptly after success or after clearing a stale slot 0 */
                retry_ms = CONFIG_SD_CARD_HOTPLUG_CHECK_MS;
            } else {
                retry_ms = retry_ms * 2;
                if (retry_ms > max_retry_ms) {
                    retry_ms = max_retry_ms;
                }
            }
        }
        xSemaphoreGive(s_lock);
    }
}

esp_err_t sd_manager_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    ESP_RETURN_ON_FALSE(s_lock != NULL, ESP_ERR_NO_MEM, TAG, "mutex alloc failed");

    /* Configure GPIO45 once; start with card power off (GPIO45 high) */
    gpio_config_t pwr_cfg = {
        .pin_bit_mask = 1ULL << SD_VDD_EN_PIN,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&pwr_cfg), TAG, "SD_VDD_EN config failed");
    ESP_RETURN_ON_ERROR(gpio_set_level(SD_VDD_EN_PIN, !SD_VDD_EN_ACTIVE),
                        TAG, "SD_VDD_EN power-off failed");

    xSemaphoreTake(s_lock, portMAX_DELAY);
    sd_manager_mount();
    xSemaphoreGive(s_lock);

    xTaskCreate(sd_monitor_task, "sd_monitor", 4096, NULL, 5, NULL);
    return ESP_OK;
}

bool sd_manager_is_mounted(void)
{
    return s_mounted;
}

sdmmc_card_t *sd_manager_get_card(void)
{
    return s_card;
}

esp_err_t sd_manager_info(uint64_t *total_bytes, uint64_t *free_bytes)
{
    if (!s_mounted || s_card == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (total_bytes != NULL) {
        *total_bytes = (uint64_t)s_card->csd.capacity * s_card->csd.sector_size;
    }
    if (free_bytes != NULL) {
        struct statvfs st;
        if (statvfs(SD_MOUNT_POINT, &st) != 0) {
            return ESP_FAIL;
        }
        *free_bytes = (uint64_t)st.f_bavail * st.f_frsize;
    }
    return ESP_OK;
}

esp_err_t sd_manager_write_file(const char *path, const void *data, size_t len, bool append)
{
    if (!s_mounted || path == NULL || data == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (strncmp(path, SD_MOUNT_POINT "/", strlen(SD_MOUNT_POINT) + 1) != 0) {
        return ESP_ERR_INVALID_ARG;
    }
    FILE *f = fopen(path, append ? "ab" : "wb");
    if (f == NULL) {
        ESP_LOGE(TAG, "Failed to open %s for writing", path);
        return ESP_FAIL;
    }
    size_t written = fwrite(data, 1, len, f);
    int flush_ret = fflush(f);
    int close_ret = fclose(f);
    if (written != len || flush_ret != 0 || close_ret != 0) {
        ESP_LOGE(TAG, "Failed to write %s (wrote %u/%u)", path, (unsigned)written, (unsigned)len);
        return ESP_FAIL;
    }
    return ESP_OK;
}

esp_err_t sd_manager_read_file(const char *path, void *buf, size_t buf_size, size_t *out_len)
{
    if (!s_mounted || path == NULL || buf == NULL || out_len == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (strncmp(path, SD_MOUNT_POINT "/", strlen(SD_MOUNT_POINT) + 1) != 0) {
        return ESP_ERR_INVALID_ARG;
    }
    FILE *f = fopen(path, "rb");
    if (f == NULL) {
        ESP_LOGE(TAG, "Failed to open %s for reading", path);
        return ESP_ERR_NOT_FOUND;
    }
    size_t n = fread(buf, 1, buf_size, f);
    fclose(f);
    *out_len = n;
    return ESP_OK;
}

esp_err_t sd_manager_list_json(const char *path, char *out, size_t out_size)
{
    if (!s_mounted || path == NULL || out == NULL || out_size < 4) {
        return ESP_ERR_INVALID_STATE;
    }
    if (strncmp(path, SD_MOUNT_POINT, strlen(SD_MOUNT_POINT)) != 0) {
        return ESP_ERR_INVALID_ARG;
    }

    DIR *dir = opendir(path);
    if (dir == NULL) {
        return ESP_ERR_NOT_FOUND;
    }

    size_t pos = 0;
    out[pos++] = '[';
    struct dirent *ent;
    bool first = true;
    while ((ent = readdir(dir)) != NULL && pos + 96 < out_size) {
        if (strcmp(ent->d_name, ".") == 0 || strcmp(ent->d_name, "..") == 0) {
            continue;
        }
        char full[256];
        int n = snprintf(full, sizeof(full), "%s/%s", path, ent->d_name);
        if (n <= 0 || n >= (int)sizeof(full)) {
            continue;
        }
        struct stat st;
        if (stat(full, &st) != 0) {
            continue;
        }
        /* Escape quotes/backslashes in the name for JSON */
        char escaped[64];
        size_t e = 0;
        for (const char *p = ent->d_name; *p && e + 2 < sizeof(escaped); p++) {
            if (*p == '"' || *p == '\\') {
                escaped[e++] = '\\';
            }
            escaped[e++] = *p;
        }
        escaped[e] = '\0';
        n = snprintf(out + pos, out_size - pos, "%s{\"name\":\"%s\",\"size\":%lu,\"dir\":%s}",
                     first ? "" : ",", escaped, (unsigned long)st.st_size,
                     S_ISDIR(st.st_mode) ? "true" : "false");
        if (n < 0 || (size_t)n >= out_size - pos) {
            break;
        }
        pos += (size_t)n;
        first = false;
    }
    closedir(dir);
    if (pos + 2 >= out_size) {
        return ESP_ERR_INVALID_SIZE;
    }
    out[pos++] = ']';
    out[pos] = '\0';
    return ESP_OK;
}
