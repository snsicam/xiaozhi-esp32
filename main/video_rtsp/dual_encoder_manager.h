/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include "esp_err.h"
#include "esp_h264_enc_dual.h"
#include "rtsp_params.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VIDEO_RTSP_STREAM_COUNT 2
#define VIDEO_RTSP_STREAM_MAIN  0
#define VIDEO_RTSP_STREAM_SUB   1

typedef struct {
    uint16_t width;
    uint16_t height;
    uint32_t bitrate;
    uint8_t gop;
    uint8_t fps;
    uint8_t qp_min;
    uint8_t qp_max;
} dual_encoder_stream_cfg_t;

typedef struct {
    dual_encoder_stream_cfg_t stream[VIDEO_RTSP_STREAM_COUNT];
} dual_encoder_config_t;

typedef struct {
    esp_h264_enc_dual_handle_t handle;
    uint8_t *out_buf[VIDEO_RTSP_STREAM_COUNT];
    uint32_t out_buf_len[VIDEO_RTSP_STREAM_COUNT];
    uint32_t in_len[VIDEO_RTSP_STREAM_COUNT];
    uint8_t expected_idx;
} dual_encoder_t;

typedef struct {
    bool bitrate[VIDEO_RTSP_STREAM_COUNT];
    bool gop[VIDEO_RTSP_STREAM_COUNT];
    bool fps[VIDEO_RTSP_STREAM_COUNT];
    bool force_idr;
} dual_encoder_pending_t;

/**
 * @brief Create the dual hardware H.264 encoder and its aligned bitstream buffers.
 *
 * cfg0 is the main stream and cfg1 is the sub stream; both must share the same GOP.
 */
esp_err_t dual_encoder_init(const dual_encoder_config_t *cfg, dual_encoder_t *enc);

/**
 * @brief Open the dual encoder (call before encoding frames).
 */
esp_err_t dual_encoder_open(dual_encoder_t *enc);

/**
 * @brief Encode one frame pair in strict 0, 1 order.
 *
 * On overflow, both coded frames are dropped and the library forces the next
 * pair to IDR; *out0_len and *out1_len are set to 0 with ESP_OK returned.
 * On other errors the encoder state is reset and must be restarted from index 0.
 */
esp_err_t dual_encoder_encode_pair(dual_encoder_t *enc,
                                   const uint8_t *main_frame,
                                   const uint8_t *sub_frame,
                                   uint32_t *out0_len,
                                   uint32_t *out1_len);

/**
 * @brief Apply pending dynamic parameter changes at a frame boundary.
 *
 * Must be called from the encoding task, never from an RTSP client task.
 * GOP is synchronized on both hardware handles (shared by the dual encoder);
 * force_idr on either handle triggers IDR on both streams.
 */
esp_err_t dual_encoder_apply_pending(dual_encoder_t *enc,
                                     const dual_encoder_pending_t *pending,
                                     const video_rtsp_enc_params_t params[VIDEO_RTSP_STREAM_COUNT]);

/**
 * @brief Get the coded H.264 Annex-B bitstream for the last encoded pair.
 */
void dual_encoder_get_output(const dual_encoder_t *enc, uint8_t stream,
                             const uint8_t **data, uint32_t *len);

/**
 * @brief Close the dual encoder without deleting it (call after encoding stops).
 */
void dual_encoder_close(dual_encoder_t *enc);

/**
 * @brief Close and release the dual encoder and its buffers.
 */
void dual_encoder_deinit(dual_encoder_t *enc);

#ifdef __cplusplus
}
#endif
