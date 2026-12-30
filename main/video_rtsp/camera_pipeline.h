/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include "esp_err.h"
#include "driver/i2c_master.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Four V4L2 buffers: the encoder holds one (~35ms at 1080p), the single-slot
 * mailbox holds the newest captured frame, and two remain in the V4L2 queue
 * so the sensor always has a buffer to write into. With only 3 the V4L2 queue
 * occasionally runs empty and capture stalls behind the encoder (~1ms/frame
 * lost at 28fps). With 2, DQBUF waits for the encoder to release its buffer
 * plus the next sensor frame, quantising capture to ~66.7ms (15fps). */
#define CAM_BUFFER_COUNT    4
#define ISP_NUM_PROFILES    6

/* Native sensor capture resolution (RAW10 1920x1080 30fps).
 * ISP VIDIOC_S_FMT requires the requested size to match the sensor mode. */
#define CAMERA_CAPTURE_WIDTH   CONFIG_RTSP_CAMERA_WIDTH
#define CAMERA_CAPTURE_HEIGHT  CONFIG_RTSP_CAMERA_HEIGHT

typedef struct {
    int cap_fd;                             /* V4L2 capture device fd (/dev/video0) */
    uint8_t *cap_buffer[CAM_BUFFER_COUNT];  /* MMAP'd capture buffers */
    uint32_t cap_buf_size[CAM_BUFFER_COUNT];
    uint32_t width;
    uint32_t height;
    uint32_t pixel_format;                  /* Current ISP output format */
} camera_ctx_t;

/**
 * @brief Prepare sensor-specific control on the board's existing I2C bus.
 *
 * esp_video_init() and MIPI PHY/XCLK setup are already performed by the
 * board's EspVideo constructor; for OV5647 this attaches the SCCB device
 * to allow raw AWB / AGC ceiling register writes from the RTSP pipeline.
 * For sensors controlled by the driver and IPA (e.g. SC2336), this is a no-op.
 */
esp_err_t camera_pipeline_init(i2c_master_bus_handle_t i2c_bus);

/**
 * @brief Open the camera capture device and query capabilities
 */
esp_err_t camera_open(camera_ctx_t *ctx);

/**
 * @brief Configure camera format, allocate buffers, and start streaming
 *
 * @param ctx       Camera context
 * @param width     Desired width
 * @param height    Desired height
 * @param pixfmt    V4L2 pixel format for ISP output (e.g. V4L2_PIX_FMT_YUYV, V4L2_PIX_FMT_YUV420)
 */
esp_err_t camera_start(camera_ctx_t *ctx, uint32_t width, uint32_t height, uint32_t pixfmt);

/**
 * @brief Stop streaming while keeping buffers mapped
 */
esp_err_t camera_streamoff(camera_ctx_t *ctx);

/**
 * @brief Stop streaming (if needed) and release buffers
 */
esp_err_t camera_stop(camera_ctx_t *ctx);

/**
 * @brief Close the V4L2 capture device after camera_stop()
 */
void camera_close(camera_ctx_t *ctx);

/**
 * @brief Dequeue a captured frame. Returns buffer index.
 */
esp_err_t camera_dequeue(camera_ctx_t *ctx, uint32_t *buf_index, uint32_t *bytesused);

/**
 * @brief Re-queue a buffer after processing
 */
esp_err_t camera_enqueue(camera_ctx_t *ctx, uint32_t buf_index);

/**
 * @brief Apply an ISP color profile (CCM + WB + gamma + sharpen)
 *
 * @param profile_idx  Profile index 0..ISP_NUM_PROFILES-1
 */
void camera_apply_isp_profile(int profile_idx);

#ifdef __cplusplus
}
#endif
