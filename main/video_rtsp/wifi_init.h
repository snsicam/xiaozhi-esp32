/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initialize WiFi stack on the ESP32-C5 companion without starting STA.
 *
 * Creates netif/event loop/NVS/default STA netif and calls esp_wifi_init().
 * Used by BLE provisioning as well as normal startup. Safe after eth_init().
 */
esp_err_t wifi_init_base(void);

/**
 * @brief Apply STA credentials and start connecting in the background.
 * Must be called after wifi_init_base().
 */
esp_err_t wifi_apply_config(const char *ssid, const char *password);

/**
 * @brief Initialize WiFi station using CONFIG_WIFI_SSID / CONFIG_WIFI_PASSWORD.
 */
esp_err_t wifi_init(void);

/**
 * @brief True if @p local_ip (network byte order) is the WiFi STA address.
 */
bool wifi_sta_is_local_ip(uint32_t local_ip);

#ifdef __cplusplus
}
#endif
