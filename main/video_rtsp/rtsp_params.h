/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include "esp_err.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VIDEO_RTSP_STREAM_MAIN  0
#define VIDEO_RTSP_STREAM_SUB   1
#if CONFIG_RTSP_SUB_STREAM_ENABLE
#define VIDEO_RTSP_STREAM_COUNT 2
#else
#define VIDEO_RTSP_STREAM_COUNT 1
#endif

#define VIDEO_RTSP_BITRATE_MIN  500000U
#define VIDEO_RTSP_BITRATE_MAX  20000000U
#define VIDEO_RTSP_GOP_MIN      1
#define VIDEO_RTSP_GOP_MAX      120
#define VIDEO_RTSP_FPS_MIN      1
#define VIDEO_RTSP_FPS_MAX      45
#define VIDEO_RTSP_QP_MAX       51

#define VIDEO_RTSP_FIELD_BITRATE (1U << 0)
#define VIDEO_RTSP_FIELD_GOP     (1U << 1)
#define VIDEO_RTSP_FIELD_FPS     (1U << 2)
#define VIDEO_RTSP_FIELD_QP_MIN  (1U << 3)
#define VIDEO_RTSP_FIELD_QP_MAX  (1U << 4)
#define VIDEO_RTSP_FIELD_STATIC  (VIDEO_RTSP_FIELD_QP_MIN | VIDEO_RTSP_FIELD_QP_MAX)

typedef struct {
    uint32_t bitrate;   /* bps */
    uint8_t  gop;
    uint8_t  fps;
    uint8_t  qp_min;
    uint8_t  qp_max;
} video_rtsp_enc_params_t;

typedef struct {
    video_rtsp_enc_params_t stream[VIDEO_RTSP_STREAM_COUNT];
    uint8_t mask[VIDEO_RTSP_STREAM_COUNT];  /* VIDEO_RTSP_FIELD_* */
    bool    force_idr;
} video_rtsp_param_update_t;

typedef enum {
    RTSP_PARAM_OK = 0,
    RTSP_PARAM_BAD_REQUEST,
    RTSP_PARAM_NOT_IMPLEMENTED,
} rtsp_param_status_t;

/**
 * @brief Fill compile-time Kconfig defaults for both streams.
 */
void video_rtsp_params_defaults(video_rtsp_enc_params_t params[VIDEO_RTSP_STREAM_COUNT]);

/**
 * @brief Load persisted values from NVS namespace "rtsp_video" over the defaults.
 *
 * Uses the same namespace and i32 encoding as Settings("rtsp_video").
 */
esp_err_t video_rtsp_params_load(video_rtsp_enc_params_t params[VIDEO_RTSP_STREAM_COUNT]);

/**
 * @brief Persist both streams to NVS namespace "rtsp_video".
 */
esp_err_t video_rtsp_params_save(const video_rtsp_enc_params_t params[VIDEO_RTSP_STREAM_COUNT]);

/**
 * @brief Validate ranges and qp_min <= qp_max.
 */
bool video_rtsp_params_validate(const video_rtsp_enc_params_t *p);

/**
 * @brief Parse one "x-h264-*: value" text/parameters line.
 *
 * @param line        NUL-terminated line (CR/LF stripped)
 * @param stream_mask Bit 0 = main stream, bit 1 = sub stream
 * @param upd         Accumulator for all lines of one SET_PARAMETER request
 */
rtsp_param_status_t rtsp_params_parse_line(const char *line, uint8_t stream_mask,
                                           video_rtsp_param_update_t *upd);

/**
 * @brief Format GET_PARAMETER body for one stream, including width/height.
 */
int rtsp_params_format(const video_rtsp_enc_params_t *p, uint8_t stream,
                       char *buf, size_t len);

#ifdef __cplusplus
}
#endif
