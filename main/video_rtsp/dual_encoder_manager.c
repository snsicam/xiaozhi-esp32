/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "dual_encoder_manager.h"
#include "esp_h264_alloc.h"
#include "esp_h264_enc_dual_hw.h"
#include "esp_h264_enc_single_hw.h"
#include "esp_h264_enc_param.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <string.h>

static const char *TAG = "rtsp_enc";

static uint8_t *alloc_bitstream_buf(uint32_t need, uint32_t *actual)
{
    uint8_t *buf = esp_h264_aligned_calloc(16, 1, need, actual, ESP_H264_MEM_SPIRAM);
    if (buf == NULL) {
        buf = esp_h264_aligned_calloc(16, 1, need, actual, ESP_H264_MEM_INTERNAL_DMA);
    }
    return buf;
}

static void fill_enc_cfg(esp_h264_enc_cfg_t *cfg, const dual_encoder_stream_cfg_t *sc)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->pic_type = ESP_H264_RAW_FMT_O_UYY_E_VYY;
    cfg->gop = sc->gop;
    cfg->fps = sc->fps;
    cfg->res.width = sc->width;
    cfg->res.height = sc->height;
    cfg->rc.bitrate = sc->bitrate;
    cfg->rc.qp_min = sc->qp_min;
    cfg->rc.qp_max = sc->qp_max;
}

esp_err_t dual_encoder_init(const dual_encoder_config_t *cfg, dual_encoder_t *enc)
{
    ESP_RETURN_ON_FALSE(cfg && enc, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    memset(enc, 0, sizeof(*enc));

    const dual_encoder_stream_cfg_t *main = &cfg->stream[VIDEO_RTSP_STREAM_MAIN];
#if CONFIG_RTSP_SUB_STREAM_ENABLE
    const dual_encoder_stream_cfg_t *sub = &cfg->stream[VIDEO_RTSP_STREAM_SUB];
    ESP_RETURN_ON_FALSE(main->gop == sub->gop, ESP_ERR_INVALID_ARG, TAG,
                        "dual streams must use the same GOP");
    /* Hardware encodes in 16x16 macroblocks (1080 pads to 1088 internally),
     * so width must be 16-aligned while height only needs to be even. */
    ESP_RETURN_ON_FALSE((main->width & 0xF) == 0 && (main->height & 0x1) == 0 &&
                        (sub->width & 0xF) == 0 && (sub->height & 0x1) == 0,
                        ESP_ERR_INVALID_ARG, TAG, "invalid encoder dimensions");

    esp_h264_enc_cfg_dual_hw_t enc_cfg = { 0 };
    fill_enc_cfg(&enc_cfg.cfg0, main);
    fill_enc_cfg(&enc_cfg.cfg1, sub);

    esp_h264_err_t ret = esp_h264_enc_dual_hw_new(&enc_cfg, &enc->dual_handle);
    if (ret != ESP_H264_ERR_OK) {
        ESP_LOGE(TAG, "esp_h264_enc_dual_hw_new failed: %d", (int)ret);
        return ESP_FAIL;
    }
#else
    ESP_RETURN_ON_FALSE((main->width & 0xF) == 0 && (main->height & 0x1) == 0,
                        ESP_ERR_INVALID_ARG, TAG, "invalid encoder dimensions");

    esp_h264_enc_cfg_hw_t enc_cfg;
    fill_enc_cfg(&enc_cfg, main);
    esp_h264_err_t ret = esp_h264_enc_hw_new(&enc_cfg, &enc->single_handle);
    if (ret != ESP_H264_ERR_OK) {
        ESP_LOGE(TAG, "esp_h264_enc_hw_new failed: %d", (int)ret);
        return ESP_FAIL;
    }
#endif

    for (int i = 0; i < VIDEO_RTSP_STREAM_COUNT; i++) {
        const dual_encoder_stream_cfg_t *sc = &cfg->stream[i];
        enc->in_len[i] = (uint32_t)sc->width * sc->height * 3 / 2;
        /* Bitstream only needs one coded frame, not one raw YUV frame. At
         * 1920x1080/30fps an IDR frame can reach several hundred KB, so give
         * the main stream 1MB (vs 3.1MB raw) to avoid bitstream overflow. */
        uint32_t need = (i == VIDEO_RTSP_STREAM_MAIN) ? (1024 * 1024) : (256 * 1024);
        enc->out_buf[i] = alloc_bitstream_buf(need, &enc->out_buf_len[i]);
        if (!enc->out_buf[i]) {
            ESP_LOGE(TAG, "bitstream buffer %d alloc failed (%lu bytes)",
                     i, (unsigned long)enc->in_len[i]);
            dual_encoder_deinit(enc);
            return ESP_ERR_NO_MEM;
        }
        ESP_LOGI(TAG, "stream%d: %ux%u %lubps gop=%u fps=%u qp=%u-%u in=%lu out=%lu",
                 i, sc->width, sc->height, (unsigned long)sc->bitrate,
                 sc->gop, sc->fps, sc->qp_min, sc->qp_max,
                 (unsigned long)enc->in_len[i], (unsigned long)enc->out_buf_len[i]);
    }

    enc->expected_idx = VIDEO_RTSP_STREAM_MAIN;
    return ESP_OK;
}

esp_err_t dual_encoder_open(dual_encoder_t *enc)
{
    esp_h264_err_t ret;
#if CONFIG_RTSP_SUB_STREAM_ENABLE
    ESP_RETURN_ON_FALSE(enc && enc->dual_handle, ESP_ERR_INVALID_STATE, TAG, "encoder not initialized");
    ret = esp_h264_enc_dual_open(enc->dual_handle);
    if (ret != ESP_H264_ERR_OK) {
        ESP_LOGE(TAG, "esp_h264_enc_dual_open failed: %d", (int)ret);
        return ESP_FAIL;
    }
#else
    ESP_RETURN_ON_FALSE(enc && enc->single_handle, ESP_ERR_INVALID_STATE, TAG, "encoder not initialized");
    ret = esp_h264_enc_open(enc->single_handle);
    if (ret != ESP_H264_ERR_OK) {
        ESP_LOGE(TAG, "esp_h264_enc_open failed: %d", (int)ret);
        return ESP_FAIL;
    }
#endif
    enc->expected_idx = VIDEO_RTSP_STREAM_MAIN;
    return ESP_OK;
}

esp_err_t dual_encoder_encode_pair(dual_encoder_t *enc,
                                   const uint8_t *main_frame,
                                   const uint8_t *sub_frame,
                                   uint32_t *out0_len,
                                   uint32_t *out1_len)
{
    ESP_RETURN_ON_FALSE(enc && main_frame && out0_len && out1_len,
                        ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    *out0_len = 0;
    *out1_len = 0;
    ESP_RETURN_ON_FALSE(enc->expected_idx == VIDEO_RTSP_STREAM_MAIN,
                        ESP_ERR_INVALID_STATE, TAG, "pair out of sync");

#if !CONFIG_RTSP_SUB_STREAM_ENABLE
    ESP_RETURN_ON_FALSE(enc->single_handle, ESP_ERR_INVALID_STATE, TAG, "encoder not initialized");
    esp_h264_enc_in_frame_t in0 = {
        .raw_data = { .buffer = (uint8_t *)main_frame, .len = enc->in_len[VIDEO_RTSP_STREAM_MAIN] },
    };
    esp_h264_enc_out_frame_t out0 = {
        .raw_data = { .buffer = enc->out_buf[VIDEO_RTSP_STREAM_MAIN],
                      .len = enc->out_buf_len[VIDEO_RTSP_STREAM_MAIN] },
    };
    int64_t t0 = esp_timer_get_time();
    esp_h264_err_t ret = esp_h264_enc_process(enc->single_handle, &in0, &out0);
    enc->enc_us[0] = (uint32_t)(esp_timer_get_time() - t0);
    if (ret == ESP_H264_ERR_OVERFLOW) {
        ESP_LOGW(TAG, "bitstream overflow, dropping frame");
        return ESP_OK;
    }
    if (ret != ESP_H264_ERR_OK) {
        ESP_LOGE(TAG, "process failed: %d", (int)ret);
        return ESP_FAIL;
    }
    *out0_len = out0.length;
    return ESP_OK;
#else
    ESP_RETURN_ON_FALSE(enc->dual_handle && sub_frame,
                        ESP_ERR_INVALID_STATE, TAG, "encoder not initialized");

    esp_h264_enc_in_frame_t in0 = {
        .raw_data = { .buffer = (uint8_t *)main_frame, .len = enc->in_len[VIDEO_RTSP_STREAM_MAIN] },
    };
    esp_h264_enc_in_frame_t in1 = {
        .raw_data = { .buffer = (uint8_t *)sub_frame, .len = enc->in_len[VIDEO_RTSP_STREAM_SUB] },
    };
    esp_h264_enc_out_frame_t out0 = {
        .raw_data = { .buffer = enc->out_buf[VIDEO_RTSP_STREAM_MAIN],
                      .len = enc->out_buf_len[VIDEO_RTSP_STREAM_MAIN] },
    };
    esp_h264_enc_out_frame_t out1 = {
        .raw_data = { .buffer = enc->out_buf[VIDEO_RTSP_STREAM_SUB],
                      .len = enc->out_buf_len[VIDEO_RTSP_STREAM_SUB] },
    };

    /* Strict 0, 1 alternation even if stream 0 overflows: the library keeps its
     * internal 0/1 toggle in sync and forces the next pair to IDR. */
    int64_t t0 = esp_timer_get_time();
    esp_h264_err_t ret0 = esp_h264_enc_dual_process_one(enc->dual_handle, 0, &in0, &out0);
    enc->enc_us[0] = (uint32_t)(esp_timer_get_time() - t0);
    int64_t t1 = esp_timer_get_time();
    esp_h264_err_t ret1 = esp_h264_enc_dual_process_one(enc->dual_handle, 1, &in1, &out1);
    enc->enc_us[1] = (uint32_t)(esp_timer_get_time() - t1);

    if (ret0 == ESP_H264_ERR_OVERFLOW || ret1 == ESP_H264_ERR_OVERFLOW) {
        ESP_LOGW(TAG, "bitstream overflow (ret0=%d ret1=%d), dropping frame pair",
                 (int)ret0, (int)ret1);
        return ESP_OK;
    }
    if (ret0 != ESP_H264_ERR_OK || ret1 != ESP_H264_ERR_OK) {
        ESP_LOGE(TAG, "process_one failed (ret0=%d ret1=%d)", (int)ret0, (int)ret1);
        /* Fatal errors reset the library's next expected index to 0. */
        enc->expected_idx = VIDEO_RTSP_STREAM_MAIN;
        return ESP_FAIL;
    }

    *out0_len = out0.length;
    *out1_len = out1.length;
    return ESP_OK;
#endif
}

esp_err_t dual_encoder_apply_pending(dual_encoder_t *enc,
                                     const dual_encoder_pending_t *pending,
                                     const video_rtsp_enc_params_t params[VIDEO_RTSP_STREAM_COUNT])
{
    ESP_RETURN_ON_FALSE(enc && pending && params,
                        ESP_ERR_INVALID_STATE, TAG, "encoder not open");
    esp_h264_enc_param_hw_handle_t hw[VIDEO_RTSP_STREAM_COUNT] = { NULL };
    esp_h264_err_t ret;
#if CONFIG_RTSP_SUB_STREAM_ENABLE
    ESP_RETURN_ON_FALSE(enc->dual_handle, ESP_ERR_INVALID_STATE, TAG, "encoder not open");
    ret = esp_h264_enc_dual_hw_get_param_hd0(enc->dual_handle, &hw[0]);
    if (ret == ESP_H264_ERR_OK) {
        ret = esp_h264_enc_dual_hw_get_param_hd1(enc->dual_handle, &hw[1]);
    }
    if (ret != ESP_H264_ERR_OK || !hw[0] || !hw[1]) {
        ESP_LOGE(TAG, "get dual param handles failed: %d", (int)ret);
        return ESP_FAIL;
    }
#else
    ESP_RETURN_ON_FALSE(enc->single_handle, ESP_ERR_INVALID_STATE, TAG, "encoder not open");
    ret = esp_h264_enc_hw_get_param_hd(enc->single_handle, &hw[0]);
    if (ret != ESP_H264_ERR_OK || !hw[0]) {
        ESP_LOGE(TAG, "get single param handle failed: %d", (int)ret);
        return ESP_FAIL;
    }
#endif

    bool sync_gop = pending->gop[VIDEO_RTSP_STREAM_MAIN];
#if CONFIG_RTSP_SUB_STREAM_ENABLE
    sync_gop |= pending->gop[VIDEO_RTSP_STREAM_SUB];
#endif
    for (int i = 0; i < VIDEO_RTSP_STREAM_COUNT; i++) {
        esp_h264_enc_param_handle_t h = &hw[i]->base;
        if (pending->bitrate[i]) {
            ret = esp_h264_enc_set_bitrate(h, params[i].bitrate);
            if (ret != ESP_H264_ERR_OK) {
                ESP_LOGW(TAG, "set_bitrate(%d) failed: %d", i, (int)ret);
            } else {
                ESP_LOGI(TAG, "stream%d bitrate -> %lu", i, (unsigned long)params[i].bitrate);
            }
        }
        if (pending->fps[i]) {
            ret = esp_h264_enc_set_fps(h, params[i].fps);
            if (ret != ESP_H264_ERR_OK) {
                ESP_LOGW(TAG, "set_fps(%d) failed: %d", i, (int)ret);
            } else {
                ESP_LOGI(TAG, "stream%d fps -> %u", i, params[i].fps);
            }
        }
        if (sync_gop) {
            uint8_t gop = params[VIDEO_RTSP_STREAM_MAIN].gop;
            ret = esp_h264_enc_set_gop(h, gop);
            if (ret != ESP_H264_ERR_OK) {
                ESP_LOGW(TAG, "set_gop(%d) failed: %d", i, (int)ret);
            } else {
                ESP_LOGI(TAG, "stream%d gop -> %u", i, gop);
            }
        }
    }

    if (pending->force_idr) {
        ret = esp_h264_enc_force_idr(&hw[0]->base);
        if (ret != ESP_H264_ERR_OK) {
            ESP_LOGW(TAG, "force_idr failed: %d", (int)ret);
        } else {
            ESP_LOGI(TAG, "forced IDR on both streams");
        }
    }
    return ESP_OK;
}

void dual_encoder_get_output(const dual_encoder_t *enc, uint8_t stream,
                             const uint8_t **data, uint32_t *len)
{
    if (!enc || stream >= VIDEO_RTSP_STREAM_COUNT || !data || !len) {
        return;
    }
    *data = enc->out_buf[stream];
    *len = enc->out_buf_len[stream];
}

void dual_encoder_close(dual_encoder_t *enc)
{
    if (!enc) {
        return;
    }
#if CONFIG_RTSP_SUB_STREAM_ENABLE
    if (enc->dual_handle) {
        (void)esp_h264_enc_dual_close(enc->dual_handle);
    }
#else
    if (enc->single_handle) {
        (void)esp_h264_enc_close(enc->single_handle);
    }
#endif
    enc->expected_idx = VIDEO_RTSP_STREAM_MAIN;
}

void dual_encoder_deinit(dual_encoder_t *enc)
{
    if (!enc) {
        return;
    }
#if CONFIG_RTSP_SUB_STREAM_ENABLE
    if (enc->dual_handle) {
        dual_encoder_close(enc);
        (void)esp_h264_enc_dual_del(enc->dual_handle);
        enc->dual_handle = NULL;
    }
#else
    if (enc->single_handle) {
        dual_encoder_close(enc);
        (void)esp_h264_enc_del(enc->single_handle);
        enc->single_handle = NULL;
    }
#endif
    for (int i = 0; i < VIDEO_RTSP_STREAM_COUNT; i++) {
        if (enc->out_buf[i]) {
            esp_h264_free(enc->out_buf[i]);
            enc->out_buf[i] = NULL;
        }
    }
    enc->expected_idx = VIDEO_RTSP_STREAM_MAIN;
}
