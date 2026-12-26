/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include "esp_err.h"
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t src_width;
    uint32_t src_height;
    uint32_t dst_width;
    uint32_t dst_height;
} ppa_scaler_config_t;

typedef struct ppa_scaler_t *ppa_scaler_handle_t;

/**
 * @brief Register a PPA SRM client and validate the YUV420 scaling ratio.
 *
 * Only ratios exactly representable by PPA SRM 1/16 quantization with an even
 * numerator (YUV420) are accepted; no software fallback is provided.
 */
esp_err_t ppa_scaler_init(const ppa_scaler_config_t *cfg, ppa_scaler_handle_t *out);

/**
 * @brief Scale one YUV420 frame using PPA SRM (blocking).
 *
 * Performs cache writeback on @p src before DMA and cache invalidate on @p dst
 * after DMA.
 */
esp_err_t ppa_scaler_scale(ppa_scaler_handle_t scaler, const uint8_t *src,
                           uint8_t *dst, uint32_t dst_buf_size);

/**
 * @brief Invalidate CPU cache lines for a DMA-written buffer.
 */
void ppa_scaler_invalidate_cache(void *addr, size_t len);

/**
 * @brief Unregister the PPA SRM client and release the scaler.
 */
void ppa_scaler_deinit(ppa_scaler_handle_t scaler);

#ifdef __cplusplus
}
#endif
