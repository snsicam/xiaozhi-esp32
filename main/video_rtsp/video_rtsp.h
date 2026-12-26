/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdint.h>
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "rtsp_params.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Called with the camera mutex held before/after RTSP owns /dev/video0.
 *
 * The board uses this to suspend/resume the vision-question-answering camera
 * so both paths never issue VIDIOC_S_FMT / STREAMON concurrently.
 */
typedef esp_err_t (*video_rtsp_camera_arbiter_cb)(void* ctx);

/**
 * @brief Register board-level camera suspend/resume callbacks (before video_rtsp_start).
 */
void video_rtsp_set_camera_arbiter(video_rtsp_camera_arbiter_cb suspend,
                                   video_rtsp_camera_arbiter_cb resume, void* ctx);

/**
 * @brief Start the RTSP server and initialize the dual-stream pipeline resources.
 *
 * Only initializes resources (camera I2C, PPA scaler, dual encoder, queues).
 * Does NOT open the RTSP TCP listener — call video_rtsp_on_network_ready()
 * once the board has a working network interface (got IP) to start it.
 * This ordering prevents socket() calls before the lwIP tcpip thread/mbox
 * is up, which would otherwise trip the "Invalid mbox" assertion.
 *
 * Does not open or start the camera; that happens only while a client is PLAYING.
 */
esp_err_t video_rtsp_start(i2c_master_bus_handle_t i2c_bus);

/**
 * @brief Notify the RTSP module that the network interface is ready.
 *
 * Safe to call multiple times (e.g. on every got-ip / link-up event).
 * Starts the RTSP TCP listener task on the first successful call; no-op
 * afterwards. Must be called only after lwIP tcpip_mbox exists (i.e. after
 * esp_netif_init() + got-ip), otherwise socket() would assert.
 */
esp_err_t video_rtsp_on_network_ready(void);

/**
 * @brief Start a periodic CPU-usage monitor task.
 *
 * Logs per-core CPU usage (derived from IDLE task runtime deltas) every
 * 5 seconds. Ported from esp32p4-uvc-video/main/perf_monitor.c.
 */
esp_err_t video_rtsp_perf_monitor_start(void);

/**
 * @brief Mutual exclusion between RTSP camera start/stop and board Camera::Capture().
 */
void video_rtsp_camera_lock(void);
void video_rtsp_camera_unlock(void);

/**
 * @brief Read current encoder parameters for @p stream (0 main / 1 sub).
 */
esp_err_t video_rtsp_get_params(uint8_t stream, video_rtsp_enc_params_t* out);

/**
 * @brief Update encoder parameters.
 *
 * bitrate/gop/fps are applied at the next frame boundary without interrupting
 * playback; qp_min/qp_max are static and require video_rtsp_reconfigure().
 * Returns ESP_ERR_INVALID_STATE if the encoder is not running, and
 * ESP_ERR_NOT_SUPPORTED for out-of-range values.
 */
esp_err_t video_rtsp_set_params(uint8_t stream, const video_rtsp_enc_params_t* in, bool persist);

/**
 * @brief Force an IDR frame on both streams at the next frame boundary.
 */
esp_err_t video_rtsp_force_idr(void);

/**
 * @brief Stop streaming, rebuild the dual encoder with current static params, and resume.
 */
esp_err_t video_rtsp_reconfigure(void);

#ifdef __cplusplus
}
#endif
