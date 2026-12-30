/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "ppa_scaler.h"
#include "driver/ppa.h"
#include "esp_cache.h"
#include "esp_check.h"
#include "esp_log.h"
#include <stdlib.h>

static const char *TAG = "rtsp_ppa";

#define PPA_SRM_SCALE_FRAG_MAX 16
#define PPA_MIN_DIM            80

typedef struct ppa_scaler_t {
    ppa_client_handle_t client;
    ppa_srm_oper_config_t srm;
    uint32_t src_width;
    uint32_t src_height;
    uint32_t dst_width;
    uint32_t dst_height;
    uint32_t src_len;
} ppa_scaler_impl_t;

void ppa_scaler_invalidate_cache(void *addr, size_t len)
{
    if (!addr || len == 0) {
        return;
    }

    size_t line = esp_cache_get_line_size_by_addr(addr);
    if (line == 0) {
        return;
    }

    uintptr_t start = (uintptr_t)addr & ~(uintptr_t)(line - 1);
    uintptr_t end = ((uintptr_t)addr + len + line - 1) & ~(uintptr_t)(line - 1);
    (void)esp_cache_msync((void *)start, end - start, ESP_CACHE_MSYNC_FLAG_DIR_M2C);
}

static void cache_writeback(const void *addr, size_t len)
{
    (void)esp_cache_msync((void *)addr, len,
                          ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED);
}

/* PPA SRM YUV420 requires even dimensions (not necessarily multiples of 16).
 * E.g. 1920x1080 -> 960x540 with 0.5x scaling is valid. */
static bool valid_yuv420_dim(uint32_t w, uint32_t h)
{
    return w >= PPA_MIN_DIM && h >= PPA_MIN_DIM &&
           (w & 1U) == 0 && (h & 1U) == 0;
}

static bool valid_srm_ratio(uint32_t src, uint32_t dst, uint32_t *frag_out)
{
    if (dst == 0 || dst > src) {
        return false;
    }
    uint32_t frag = (dst * PPA_SRM_SCALE_FRAG_MAX) / src;
    /* YUV420 SRM requires an even fractional numerator. */
    if ((frag & 1U) != 0 || frag >= PPA_SRM_SCALE_FRAG_MAX) {
        return false;
    }
    uint32_t scaled = src * frag / PPA_SRM_SCALE_FRAG_MAX;
    if (scaled != dst) {
        return false;
    }
    *frag_out = frag;
    return true;
}

esp_err_t ppa_scaler_init(const ppa_scaler_config_t *cfg, ppa_scaler_handle_t *out)
{
    ESP_RETURN_ON_FALSE(cfg && out, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    *out = NULL;

    ESP_RETURN_ON_FALSE(valid_yuv420_dim(cfg->src_width, cfg->src_height) &&
                        valid_yuv420_dim(cfg->dst_width, cfg->dst_height),
                        ESP_ERR_INVALID_ARG, TAG,
                        "YUV420 dimensions must be even and >= %d", PPA_MIN_DIM);

    uint32_t frag_x = 0, frag_y = 0;
    ESP_RETURN_ON_FALSE(valid_srm_ratio(cfg->src_width, cfg->dst_width, &frag_x) &&
                        valid_srm_ratio(cfg->src_height, cfg->dst_height, &frag_y),
                        ESP_ERR_INVALID_ARG, TAG,
                        "unsupported PPA SRM ratio %lux%lu -> %lux%lu",
                        (unsigned long)cfg->src_width, (unsigned long)cfg->src_height,
                        (unsigned long)cfg->dst_width, (unsigned long)cfg->dst_height);

    ppa_scaler_impl_t *scaler = calloc(1, sizeof(*scaler));
    ESP_RETURN_ON_FALSE(scaler, ESP_ERR_NO_MEM, TAG, "scaler alloc failed");

    ppa_client_config_t ppa_cfg = {
        .oper_type = PPA_OPERATION_SRM,
    };
    esp_err_t ret = ppa_register_client(&ppa_cfg, &scaler->client);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "ppa_register_client failed: %s", esp_err_to_name(ret));
        free(scaler);
        return ret;
    }

    const float scale_x = (float)frag_x / (float)PPA_SRM_SCALE_FRAG_MAX;
    const float scale_y = (float)frag_y / (float)PPA_SRM_SCALE_FRAG_MAX;
    scaler->srm = (ppa_srm_oper_config_t) {
        .in = {
            .pic_w = cfg->src_width,
            .pic_h = cfg->src_height,
            .block_w = cfg->src_width,
            .block_h = cfg->src_height,
            .srm_cm = PPA_SRM_COLOR_MODE_YUV420,
            .yuv_range = PPA_COLOR_RANGE_LIMIT,
            .yuv_std = PPA_COLOR_CONV_STD_RGB_YUV_BT601,
        },
        .out = {
            .pic_w = cfg->dst_width,
            .pic_h = cfg->dst_height,
            .srm_cm = PPA_SRM_COLOR_MODE_YUV420,
            .yuv_range = PPA_COLOR_RANGE_LIMIT,
            .yuv_std = PPA_COLOR_CONV_STD_RGB_YUV_BT601,
        },
        .rotation_angle = PPA_SRM_ROTATION_ANGLE_0,
        .scale_x = scale_x,
        .scale_y = scale_y,
        .mode = PPA_TRANS_MODE_BLOCKING,
    };
    scaler->src_width = cfg->src_width;
    scaler->src_height = cfg->src_height;
    scaler->dst_width = cfg->dst_width;
    scaler->dst_height = cfg->dst_height;
    scaler->src_len = cfg->src_width * cfg->src_height * 3 / 2;

    ESP_LOGI(TAG, "PPA SRM ready: %lux%lu -> %lux%lu (scale %.4f, %.4f)",
             (unsigned long)cfg->src_width, (unsigned long)cfg->src_height,
             (unsigned long)cfg->dst_width, (unsigned long)cfg->dst_height,
             scale_x, scale_y);
    *out = scaler;
    return ESP_OK;
}

esp_err_t ppa_scaler_scale(ppa_scaler_handle_t scaler, const uint8_t *src,
                           uint8_t *dst, uint32_t dst_buf_size)
{
    ESP_RETURN_ON_FALSE(scaler && src && dst, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    uint32_t dst_len = scaler->dst_width * scaler->dst_height * 3 / 2;
    ESP_RETURN_ON_FALSE(dst_buf_size >= dst_len, ESP_ERR_INVALID_ARG, TAG,
                        "dst buffer too small: %lu < %lu",
                        (unsigned long)dst_buf_size, (unsigned long)dst_len);

    cache_writeback(src, scaler->src_len);

    scaler->srm.in.buffer = (void *)src;
    scaler->srm.out.buffer = dst;
    scaler->srm.out.buffer_size = dst_len;

    esp_err_t ret = ppa_do_scale_rotate_mirror(scaler->client, &scaler->srm);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "ppa_do_scale_rotate_mirror failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ppa_scaler_invalidate_cache(dst, dst_len);
    return ESP_OK;
}

void ppa_scaler_deinit(ppa_scaler_handle_t scaler)
{
    if (!scaler) {
        return;
    }
    if (scaler->client) {
        (void)ppa_unregister_client(scaler->client);
    }
    free(scaler);
}
