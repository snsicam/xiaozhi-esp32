/*
 * SPDX-FileCopyrightText: 2025-2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "rtsp_params.h"

#ifdef __cplusplus
extern "C" {
#endif

#define RTSP_STREAM_MAIN 0
#define RTSP_STREAM_SUB 1
#define RTSP_STREAM_COUNT VIDEO_RTSP_STREAM_COUNT
#define RTSP_DEFAULT_FPS 30

/**
 * @brief Called on the transition between no PLAYING clients and >=1 PLAYING client.
 *
 * The video pipeline uses this to start/stop camera capture and dual encoding.
 */
typedef void (*rtsp_playing_changed_cb)(void* ctx, bool playing);

typedef struct {
    esp_err_t (*get_params)(uint8_t stream, video_rtsp_enc_params_t* out);
    esp_err_t (*set_params)(uint8_t stream, const video_rtsp_enc_params_t* in, bool persist);
    esp_err_t (*force_idr)(void);
} rtsp_param_handlers_t;

/**
 * @brief Initialize the RTSP 1.0 server state (no listener yet).
 *
 * URLs: rtsp://<ip>/ch0/stream0 (main), plus rtsp://<ip>/ch0/stream1 (sub)
 * when CONFIG_RTSP_SUB_STREAM_ENABLE is set.
 * Call rtsp_server_listen() once the network is up to start accepting clients.
 */
esp_err_t rtsp_server_start(rtsp_playing_changed_cb on_playing_changed,
                            const rtsp_param_handlers_t* param_handlers, void* ctx);

/**
 * @brief Start the RTSP TCP listener task on CONFIG_RTSP_PORT.
 *
 * Must be called only after the lwIP tcpip thread/mbox is initialized
 * (i.e. after the board got an IP). Safe to call multiple times: returns
 * ESP_OK immediately if the listener task already exists.
 * Listens forever; on transient bind/listen failure it retries instead of
 * exiting, so the server recovers after a DHCP rebind or interface change.
 */
esp_err_t rtsp_server_listen(void);

/**
 * @brief Broadcast one coded H.264 frame to PLAYING clients of @p stream_id.
 */
void rtsp_server_broadcast_h264(uint8_t stream_id, const uint8_t* frame, size_t len);

/**
 * @brief Update the 90kHz RTP timestamp step for all active sessions.
 */
void rtsp_server_set_fps(uint8_t fps);

/**
 * @brief Cumulative count of frames dropped because a client's TX queue
 *        overflowed or a client resynchronised at the next IDR.
 */
uint32_t rtsp_server_get_tx_drops(void);

/**
 * @brief Snapshot cumulative per-client RTP TX statistics.
 */
typedef struct {
    uint32_t drops;        /* frames not enqueued/sent (overflow flush + IDR resync skips) */
    uint32_t overflows;    /* per-client queue-full flush events */
    uint32_t sent;         /* frames sent by rtx tasks */
    uint32_t slow_frames;  /* frames whose RTP send took > 33 ms */
    uint32_t max_send_us;  /* longest single-frame RTP send duration */
} rtsp_tx_stats_t;

void rtsp_server_get_tx_stats(rtsp_tx_stats_t* out);

#ifdef __cplusplus
}
#endif
