/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * OTA manager:
 *   - Confirms the booted app on startup (bootloader rollback protection).
 *   - Periodically checks CONFIG_FW_OTA_URL for a newer firmware version.
 *   - Supports on-demand OTA via HTTP control or ota_manager_trigger*().
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_check.h"
#include "esp_system.h"
#include "esp_ota_ops.h"
#include "esp_app_format.h"
#include "esp_https_ota.h"
#include "esp_http_client.h"
#include "ota_manager.h"

static const char *TAG = "ota_manager";

static SemaphoreHandle_t s_busy;
static SemaphoreHandle_t s_status_lock;
static ota_status_t s_status = { .state = OTA_STATE_IDLE };

typedef struct {
    char url[512];
    char cert[2048];
} ota_request_t;

static void set_state(ota_state_t state)
{
    xSemaphoreTake(s_status_lock, portMAX_DELAY);
    s_status.state = state;
    xSemaphoreGive(s_status_lock);
}

static void set_error(const char *err)
{
    xSemaphoreTake(s_status_lock, portMAX_DELAY);
    s_status.state = OTA_STATE_ERROR;
    snprintf(s_status.last_error, sizeof(s_status.last_error), "%s", err ? err : "unknown");
    xSemaphoreGive(s_status_lock);
}

static bool version_equal(const esp_app_desc_t *cur, const esp_app_desc_t *new_app)
{
    return strcmp(cur->version, new_app->version) == 0 &&
           strcmp(cur->project_name, new_app->project_name) == 0;
}

esp_err_t ota_manager_trigger(const char *url, const char *cert_pem)
{
    esp_err_t ret = ESP_OK;
    esp_https_ota_handle_t handle = NULL;

    if (url == NULL || url[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }
    if (xSemaphoreTake(s_busy, 0) != pdTRUE) {
        ESP_LOGW(TAG, "OTA already in progress");
        return ESP_ERR_INVALID_STATE;
    }

    if (cert_pem == NULL || cert_pem[0] == '\0') {
        cert_pem = (CONFIG_FW_OTA_CERT_PEM[0] != '\0') ? CONFIG_FW_OTA_CERT_PEM : NULL;
    }

    ESP_LOGI(TAG, "Starting OTA from %s", url);
    set_state(OTA_STATE_CHECKING);

    esp_http_client_config_t http_cfg = {
        .url = url,
        .cert_pem = cert_pem,
        .timeout_ms = 15000,
        .keep_alive_enable = true,
    };
    esp_https_ota_config_t ota_cfg = {
        .http_config = &http_cfg,
    };

    ret = esp_https_ota_begin(&ota_cfg, &handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_https_ota_begin failed: %s", esp_err_to_name(ret));
        set_error(esp_err_to_name(ret));
        goto done;
    }

    esp_app_desc_t new_app_info;
    ret = esp_https_ota_get_img_desc(handle, &new_app_info);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_https_ota_get_img_desc failed: %s", esp_err_to_name(ret));
        esp_https_ota_abort(handle);
        set_error(esp_err_to_name(ret));
        goto done;
    }

    const esp_app_desc_t *running = esp_app_get_description();
    ESP_LOGI(TAG, "Running: %s %s | New: %s %s",
             running->project_name, running->version,
             new_app_info.project_name, new_app_info.version);
    if (version_equal(running, &new_app_info)) {
        ESP_LOGI(TAG, "Firmware is already up to date, skipping OTA");
        esp_https_ota_abort(handle);
        ret = ESP_OK;
        set_state(OTA_STATE_IDLE);
        goto done;
    }

    set_state(OTA_STATE_DOWNLOADING);
    do {
        ret = esp_https_ota_perform(handle);
        if (ret != ESP_ERR_HTTPS_OTA_IN_PROGRESS && ret != ESP_OK) {
            ESP_LOGE(TAG, "esp_https_ota_perform failed: %s", esp_err_to_name(ret));
            esp_https_ota_abort(handle);
            set_error(esp_err_to_name(ret));
            goto done;
        }
    } while (ret == ESP_ERR_HTTPS_OTA_IN_PROGRESS);

    if (!esp_https_ota_is_complete_data_received(handle)) {
        ESP_LOGE(TAG, "Incomplete firmware image received");
        esp_https_ota_abort(handle);
        ret = ESP_FAIL;
        set_error("incomplete image");
        goto done;
    }

    ret = esp_https_ota_finish(handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_https_ota_finish failed: %s", esp_err_to_name(ret));
        set_error(esp_err_to_name(ret));
        goto done;
    }

    set_state(OTA_STATE_COMPLETED);
    ESP_LOGI(TAG, "OTA successful, rebooting into new firmware...");
    esp_restart();

done:
    xSemaphoreGive(s_busy);
    return ret;
}

static void ota_task(void *arg)
{
    ota_request_t *req = (ota_request_t *)arg;
    ota_manager_trigger(req->url, req->cert[0] ? req->cert : NULL);
    free(req);
    vTaskDelete(NULL);
}

esp_err_t ota_manager_trigger_async(const char *url, const char *cert_pem)
{
    if (url == NULL || url[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }
    ota_request_t *req = calloc(1, sizeof(ota_request_t));
    if (req == NULL) {
        return ESP_ERR_NO_MEM;
    }
    snprintf(req->url, sizeof(req->url), "%s", url);
    if (cert_pem != NULL) {
        snprintf(req->cert, sizeof(req->cert), "%s", cert_pem);
    }
    if (xTaskCreate(ota_task, "ota_worker", 8192, req, 5, NULL) != pdPASS) {
        free(req);
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

bool ota_manager_is_busy(void)
{
    return uxSemaphoreGetCount(s_busy) == 0;
}

void ota_manager_get_status(ota_status_t *out)
{
    if (out == NULL) {
        return;
    }
    xSemaphoreTake(s_status_lock, portMAX_DELAY);
    *out = s_status;
    xSemaphoreGive(s_status_lock);
}

static void ota_check_task(void *arg)
{
    const uint32_t interval_ms = CONFIG_OTA_CHECK_INTERVAL_MIN * 60 * 1000;
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(interval_ms));
        if (CONFIG_FW_OTA_URL[0] != '\0' && !ota_manager_is_busy()) {
            ota_manager_trigger(CONFIG_FW_OTA_URL, NULL);
        }
    }
}

esp_err_t ota_manager_init(void)
{
    s_busy = xSemaphoreCreateBinary();
    s_status_lock = xSemaphoreCreateMutex();
    ESP_RETURN_ON_FALSE(s_busy && s_status_lock, ESP_ERR_NO_MEM, TAG, "mutex alloc failed");
    xSemaphoreGive(s_busy);

    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_app_desc_t *desc = esp_app_get_description();
    if (running != NULL && desc != NULL) {
        snprintf(s_status.partition, sizeof(s_status.partition), "%s", running->label);
        snprintf(s_status.version, sizeof(s_status.version), "%s", desc->version);
        ESP_LOGI(TAG, "Running partition=%s, version=%s", running->label, desc->version);
    }

#ifdef CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE
    esp_err_t ret = esp_ota_mark_app_valid_cancel_rollback();
    if (ret != ESP_OK) {
        /* ESP_FAIL is expected on first boot from a factory app */
        ESP_LOGW(TAG, "Confirm bootable app: %s", esp_err_to_name(ret));
    }
#endif

    if (CONFIG_FW_OTA_URL[0] != '\0' && CONFIG_OTA_CHECK_INTERVAL_MIN > 0) {
        xTaskCreate(ota_check_task, "ota_check", 4096, NULL, 5, NULL);
        ESP_LOGI(TAG, "Periodic OTA check every %d min: %s",
                 CONFIG_OTA_CHECK_INTERVAL_MIN, CONFIG_FW_OTA_URL);
    }
    return ESP_OK;
}
