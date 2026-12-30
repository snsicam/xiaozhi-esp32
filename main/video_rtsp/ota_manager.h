/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * OTA firmware upgrade via esp_https_ota (dual ota_0/ota_1 partitions).
 */

#pragma once

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    OTA_STATE_IDLE = 0,
    OTA_STATE_CHECKING,
    OTA_STATE_DOWNLOADING,
    OTA_STATE_COMPLETED,
    OTA_STATE_ERROR,
} ota_state_t;

typedef struct {
    ota_state_t state;
    char version[32];
    char partition[32];
    char last_error[128];
} ota_status_t;

esp_err_t ota_manager_init(void);

/* Synchronous OTA: downloads, verifies, sets boot partition and reboots. */
esp_err_t ota_manager_trigger(const char *url, const char *cert_pem);

/* Non-blocking OTA (runs in a dedicated task, reboots on success). */
esp_err_t ota_manager_trigger_async(const char *url, const char *cert_pem);

bool ota_manager_is_busy(void);
void ota_manager_get_status(ota_status_t *out);

#ifdef __cplusplus
}
#endif
