/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Minimal HTTP control server for OTA triggering and SD card file access.
 * No authentication: for development/LAN use only.
 */

#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t http_control_start(void);

#ifdef __cplusplus
}
#endif
