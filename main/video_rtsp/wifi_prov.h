/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*wifi_prov_done_cb_t)(bool success, void *arg);

/**
 * @brief Check whether WiFi provisioning should start on boot.
 *
 * True when the HTTP /provision force flag is set, or when no credentials
 * are stored in NVS and CONFIG_WIFI_SSID is empty.
 */
bool wifi_prov_should_start(void);

/** @brief True while the BLE provisioning task (and C5 BT controller) is active. */
bool wifi_prov_is_running(void);

/**
 * @brief Load WiFi credentials saved by BLE provisioning from P4 NVS.
 * @return true if a non-empty SSID was found.
 */
bool wifi_prov_load_credentials(char *ssid, size_t ssid_size,
                                char *password, size_t password_size);

/**
 * @brief Start BLE provisioning (does not restart if already running).
 *
 * Enables the C5 BT controller via ESP-Hosted RPC for the duration of
 * provisioning, then disables and deinitializes it on completion/timeout.
 */
esp_err_t wifi_prov_start(void);

/**
 * @brief Request re-provisioning from HTTP /provision.
 *
 * Sets a persistent force flag in NVS and starts provisioning. The flag is
 * cleared once provisioning succeeds.
 */
esp_err_t wifi_prov_request(void);

/** @brief Register an optional callback invoked when provisioning finishes. */
void wifi_prov_set_done_callback(wifi_prov_done_cb_t cb, void *arg);

#ifdef __cplusplus
}
#endif
