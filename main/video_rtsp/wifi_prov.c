/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * BLE WiFi provisioning on ESP32-P4 with ESP32-C5 BT controller (ESP-Hosted).
 *
 * P4 runs the NimBLE host (started/stopped by protocomm_ble inside
 * network_provisioning); C5 runs a BT controller only, enabled/disabled on
 * demand through the esp_hosted_bt_controller_* RPCs. Credentials are stored
 * in P4 NVS so they survive C5 firmware updates.
 */

#include <string.h>
#include <stdio.h>
#include "sdkconfig.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_check.h"
#include "esp_wifi.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "network_provisioning/manager.h"
#include "network_provisioning/scheme_ble.h"
#include "wifi_prov.h"

#ifndef CONFIG_RTSP_WIFI_SSID
#define CONFIG_RTSP_WIFI_SSID ""
#endif

static const char *TAG = "wifi_prov";

#define NVS_NAMESPACE       "wifi_prov"
#define NVS_KEY_SSID        "ssid"
#define NVS_KEY_PASS        "password"
#define NVS_KEY_FORCE       "force"
#define PROV_END_BIT        BIT0
#define PROV_TASK_STACK     8192
#define PROV_TASK_PRIO      5

/* Declared in esp_hosted/host/esp_hosted_misc.h (private header). */
extern esp_err_t esp_hosted_bt_controller_init(void);
extern esp_err_t esp_hosted_bt_controller_deinit(bool mem_release);
extern esp_err_t esp_hosted_bt_controller_enable(void);
extern esp_err_t esp_hosted_bt_controller_disable(void);

static EventGroupHandle_t s_events;
static volatile bool s_running;
static volatile bool s_success;
static wifi_prov_done_cb_t s_done_cb;
static void *s_done_arg;

bool wifi_prov_is_running(void)
{
    return s_running;
}

bool wifi_prov_load_credentials(char *ssid, size_t ssid_size,
                                char *password, size_t password_size)
{
    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        return false;
    }

    size_t len = ssid_size;
    esp_err_t err = nvs_get_str(handle, NVS_KEY_SSID, ssid, &len);
    if (err == ESP_OK) {
        len = password_size;
        if (nvs_get_str(handle, NVS_KEY_PASS, password, &len) != ESP_OK) {
            password[0] = '\0';
        }
    }
    nvs_close(handle);
    return err == ESP_OK && ssid[0] != '\0';
}

static esp_err_t save_credentials(const char *ssid, const char *password)
{
    nvs_handle_t handle;
    ESP_RETURN_ON_ERROR(nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle), TAG, "nvs_open");
    esp_err_t err = nvs_set_str(handle, NVS_KEY_SSID, ssid);
    if (err == ESP_OK) {
        err = nvs_set_str(handle, NVS_KEY_PASS, password ? password : "");
    }
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

static esp_err_t set_force_flag(bool force)
{
    nvs_handle_t handle;
    ESP_RETURN_ON_ERROR(nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle), TAG, "nvs_open");
    esp_err_t err = force ? nvs_set_u8(handle, NVS_KEY_FORCE, 1)
                          : nvs_erase_key(handle, NVS_KEY_FORCE);
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

static bool force_flag_set(void)
{
    nvs_handle_t handle;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK) {
        return false;
    }
    uint8_t value = 0;
    esp_err_t err = nvs_get_u8(handle, NVS_KEY_FORCE, &value);
    nvs_close(handle);
    return err == ESP_OK && value != 0;
}

bool wifi_prov_should_start(void)
{
#if CONFIG_BLE_PROVISION_ENABLE
    if (force_flag_set()) {
        return true;
    }
    char ssid[33] = { 0 };
    char password[65] = { 0 };
    if (wifi_prov_load_credentials(ssid, sizeof(ssid), password, sizeof(password))) {
        return false;
    }
    return CONFIG_RTSP_WIFI_SSID[0] == '\0';
#else
    return false;
#endif
}

static void prov_event_cb(void *user_data, network_prov_cb_event_t event, void *event_data)
{
    (void)user_data;
    switch (event) {
    case NETWORK_PROV_START:
        ESP_LOGI(TAG, "BLE provisioning started");
        break;
    case NETWORK_PROV_WIFI_CRED_RECV: {
        const wifi_sta_config_t *sta = (const wifi_sta_config_t *)event_data;
        char ssid[sizeof(sta->ssid) + 1] = { 0 };
        char password[sizeof(sta->password) + 1] = { 0 };
        memcpy(ssid, sta->ssid, sizeof(sta->ssid));
        memcpy(password, sta->password, sizeof(sta->password));
        ESP_LOGI(TAG, "Received WiFi credentials: SSID='%s'", ssid);
        if (save_credentials(ssid, password) != ESP_OK) {
            ESP_LOGE(TAG, "Failed to save WiFi credentials to NVS");
        }
        break;
    }
    case NETWORK_PROV_WIFI_CRED_FAIL:
        ESP_LOGE(TAG, "Provisioned WiFi connection failed");
        break;
    case NETWORK_PROV_WIFI_CRED_SUCCESS:
        ESP_LOGI(TAG, "Provisioning succeeded, WiFi connected");
        s_success = true;
        break;
    case NETWORK_PROV_END:
        ESP_LOGI(TAG, "BLE provisioning service stopped");
        if (s_events) {
            xEventGroupSetBits(s_events, PROV_END_BIT);
        }
        break;
    default:
        break;
    }
}

static void bt_controller_stop(void)
{
    esp_err_t err = esp_hosted_bt_controller_disable();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "esp_hosted_bt_controller_disable: %s", esp_err_to_name(err));
    }
    err = esp_hosted_bt_controller_deinit(false);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "esp_hosted_bt_controller_deinit: %s", esp_err_to_name(err));
    }
}

static void prov_task(void *arg)
{
    (void)arg;
    s_running = true;
    s_success = false;
    xEventGroupClearBits(s_events, PROV_END_BIT);

    esp_err_t err = esp_hosted_bt_controller_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_hosted_bt_controller_init failed: %s", esp_err_to_name(err));
        goto finish;
    }
    err = esp_hosted_bt_controller_enable();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_hosted_bt_controller_enable failed: %s", esp_err_to_name(err));
        esp_hosted_bt_controller_deinit(false);
        goto finish;
    }

    network_prov_mgr_config_t cfg = {
        .scheme = network_prov_scheme_ble,
        .scheme_event_handler = NETWORK_PROV_EVENT_HANDLER_NONE,
        .app_event_handler = {
            .event_cb = prov_event_cb,
            .user_data = NULL,
        },
    };
    err = network_prov_mgr_init(cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "network_prov_mgr_init failed: %s", esp_err_to_name(err));
        bt_controller_stop();
        goto finish;
    }

    uint8_t mac[6] = { 0 };
    esp_wifi_get_mac(WIFI_IF_STA, mac);
    char service_name[16];
    snprintf(service_name, sizeof(service_name), "PROV_%02X%02X%02X",
             mac[3], mac[4], mac[5]);

    const char *pop = CONFIG_BLE_PROV_POP[0] != '\0' ? CONFIG_BLE_PROV_POP : NULL;
    ESP_LOGI(TAG, "BLE provisioning device='%s' pop='%s' (Espressif BLE Provisioning App)",
             service_name, pop ? pop : "(none)");

    err = network_prov_mgr_start_provisioning(NETWORK_PROV_SECURITY_1,
                                              (const void *)pop, service_name, NULL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "network_prov_mgr_start_provisioning failed: %s", esp_err_to_name(err));
        network_prov_mgr_deinit();
        bt_controller_stop();
        goto finish;
    }

    TickType_t timeout = pdMS_TO_TICKS(CONFIG_BLE_PROV_TIMEOUT_SEC * 1000);
    EventBits_t bits = xEventGroupWaitBits(s_events, PROV_END_BIT, pdTRUE, pdFALSE, timeout);
    if ((bits & PROV_END_BIT) == 0) {
        ESP_LOGW(TAG, "BLE provisioning timeout (%ds), stopping", CONFIG_BLE_PROV_TIMEOUT_SEC);
        (void)network_prov_mgr_stop_provisioning();
        xEventGroupWaitBits(s_events, PROV_END_BIT, pdTRUE, pdFALSE, pdMS_TO_TICKS(3000));
    }

    (void)network_prov_mgr_deinit();
    bt_controller_stop();
    if (s_success) {
        (void)set_force_flag(false);
    }

finish:
    s_running = false;
    ESP_LOGI(TAG, "C5 BT controller off (provisioning %s)",
             s_success ? "succeeded" : "ended");
    if (s_done_cb) {
        s_done_cb(s_success, s_done_arg);
    }
    vTaskDelete(NULL);
}

esp_err_t wifi_prov_start(void)
{
#if !CONFIG_BLE_PROVISION_ENABLE
    return ESP_ERR_NOT_SUPPORTED;
#else
    if (!s_events) {
        s_events = xEventGroupCreate();
        if (!s_events) {
            return ESP_ERR_NO_MEM;
        }
    }
    if (s_running) {
        return ESP_OK;
    }
    /* Mark running before spawning the task so WiFi event handlers do not
     * auto-connect or schedule a reconnect while provisioning takes over STA. */
    s_running = true;
    BaseType_t ok = xTaskCreate(prov_task, "wifi_prov", PROV_TASK_STACK,
                                NULL, PROV_TASK_PRIO, NULL);
    if (ok != pdTRUE) {
        s_running = false;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
#endif
}

esp_err_t wifi_prov_request(void)
{
#if !CONFIG_BLE_PROVISION_ENABLE
    return ESP_ERR_NOT_SUPPORTED;
#else
    if (s_running) {
        return ESP_OK;
    }
    esp_err_t err = set_force_flag(true);
    if (err != ESP_OK) {
        return err;
    }
    return wifi_prov_start();
#endif
}

void wifi_prov_set_done_callback(wifi_prov_done_cb_t cb, void *arg)
{
    s_done_cb = cb;
    s_done_arg = arg;
}
