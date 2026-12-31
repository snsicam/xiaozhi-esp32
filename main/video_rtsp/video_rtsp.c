/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * RTSP video pipeline:
 *   /dev/video0 (YUV420 1920x1080)
 *     -> [sub enabled] PPA SRM hardware scale 0.5x (640x480)
 *     -> hardware H.264 single or dual encoder
 *     -> rtsp_server_broadcast_h264(stream)
 *
 * The pipeline runs only while at least one RTSP client is PLAYING.
 */

#include "video_rtsp.h"
#include <stdint.h>
#include <string.h>
#include "camera_pipeline.h"
#include "dual_encoder_manager.h"
#include "esp_check.h"
#include "esp_h264_alloc.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "linux/videodev2.h"
#include "ppa_scaler.h"
#include "rtp_sender.h"
#include "rtsp_server.h"

static const char* TAG = "video_rtsp";

/* Implemented in h264_cache_wrap.c: total time spent in the encoder's
 * per-frame cache maintenance since the last call. */
uint32_t h264_cache_wrap_take_us(uint32_t *calls);

#define PIPELINE_SLOTS CAM_BUFFER_COUNT
/* Above the ISP pipeline (11) and RTSP client (10) tasks: encode_task waits
 * for the H.264 frame-done ISR, and any preemption between the ISR and the
 * task resuming is added to the measured encode time. Still below lwIP/WiFi
 * and esp_timer so networking stays responsive. */
#define PIPELINE_PRIO 12
#define PIPELINE_STACK 8192
#define ENC_STATS_INTERVAL_MS 10000

/* Per-second encoder throughput stats: distinguish encoder starvation from
 * RTP TX backpressure. Updated by pipeline tasks, snapshotted in encode_task. */
static uint32_t s_enc_frames;
static uint32_t s_cap_frames;
static uint32_t s_dq_us;
static uint32_t s_dq_cnt;
static uint32_t s_ppa_us;
static uint32_t s_enc_us;
static uint32_t s_enc_min_us = UINT32_MAX;
static uint32_t s_enc_max_us = 0;
static uint32_t s_enc_bytes[VIDEO_RTSP_STREAM_COUNT];
static volatile uint32_t s_enc_queue_drops;
static uint32_t s_prev_tx_drops;
static uint32_t s_prev_tx_ovf;
static uint32_t s_prev_tx_slow;
static uint32_t s_prev_rtp_fails;
static TickType_t s_enc_stats_tick;

/* Encode pacing: the sensor runs at 30fps while the encoder is configured for
 * s_capture_fps. Pacing at the encoder output keeps the actual frame cadence
 * aligned with h264_rc's bits_per_frame = bitrate / fps, so real bitrate stays
 * near the configured value instead of overflowing the TX queue. */
static volatile uint8_t s_capture_fps = 30;
static int64_t s_next_enc_us;
/* V4L2 buffers are calloc'd at camera_start, so the CPU cache may hold dirty
 * zero lines for them. Drop those lines once per buffer slot before the
 * encoder's first read; afterwards the CPU never touches the buffer again. */
static bool s_slot_cache_synced[PIPELINE_SLOTS];

_Static_assert(PIPELINE_SLOTS >= 2, "At least two pipeline slots are required");

static SemaphoreHandle_t s_camera_lock;
static SemaphoreHandle_t s_pipeline_mutex;
static SemaphoreHandle_t s_params_mutex;

static video_rtsp_enc_params_t s_params[VIDEO_RTSP_STREAM_COUNT];
static dual_encoder_pending_t s_pending;
static bool s_reconfigure_pending;

static video_rtsp_camera_arbiter_cb s_arbiter_suspend;
static video_rtsp_camera_arbiter_cb s_arbiter_resume;
static void* s_arbiter_ctx;

static camera_ctx_t s_camera;
static dual_encoder_t s_encoder;
#if CONFIG_RTSP_SUB_STREAM_ENABLE
static ppa_scaler_handle_t s_scaler;
#endif
static QueueHandle_t s_enc_q;
#if CONFIG_RTSP_SUB_STREAM_ENABLE
static uint8_t* s_sub_buf[PIPELINE_SLOTS];
static uint32_t s_sub_buf_len[PIPELINE_SLOTS];
static QueueHandle_t s_ppa_q;
#endif

static volatile bool s_pipeline_run;
static bool s_started;
static TaskHandle_t s_cap_task;
static TaskHandle_t s_enc_task;
#if CONFIG_RTSP_SUB_STREAM_ENABLE
static TaskHandle_t s_ppa_task;
#endif

/* Pipeline task stacks live in PSRAM (via xTaskCreateStatic) to keep the
 * precious internal SRAM free for the audio engine, lwIP and RPC tasks.
 * Pipeline tasks are compute-bound (V4L2/PPA/H.264), not latency-critical,
 * so PSRAM stack access overhead is acceptable. Mirrors the wake-word and
 * AFE engine pattern already used in this project. */
static StackType_t* s_cap_stack;
static StackType_t* s_enc_stack;
static StaticTask_t s_cap_tcb;
static StaticTask_t s_enc_tcb;
#if CONFIG_RTSP_SUB_STREAM_ENABLE
static StackType_t* s_ppa_stack;
static StaticTask_t s_ppa_tcb;
#endif

static BaseType_t alloc_pipeline_stacks(void) {
    if (!s_cap_stack) {
        s_cap_stack = heap_caps_malloc(PIPELINE_STACK * sizeof(StackType_t), MALLOC_CAP_SPIRAM);
    }
    if (!s_enc_stack) {
        s_enc_stack = heap_caps_malloc(PIPELINE_STACK * sizeof(StackType_t), MALLOC_CAP_SPIRAM);
    }
#if CONFIG_RTSP_SUB_STREAM_ENABLE
    if (!s_ppa_stack) {
        s_ppa_stack = heap_caps_malloc(PIPELINE_STACK * sizeof(StackType_t), MALLOC_CAP_SPIRAM);
    }
    return (s_cap_stack && s_ppa_stack && s_enc_stack) ? pdPASS : pdFAIL;
#else
    return (s_cap_stack && s_enc_stack) ? pdPASS : pdFAIL;
#endif
}

void video_rtsp_camera_lock(void) {
    if (s_camera_lock) {
        xSemaphoreTake(s_camera_lock, portMAX_DELAY);
    }
}

void video_rtsp_camera_unlock(void) {
    if (s_camera_lock) {
        xSemaphoreGive(s_camera_lock);
    }
}

void video_rtsp_set_camera_arbiter(video_rtsp_camera_arbiter_cb suspend,
                                   video_rtsp_camera_arbiter_cb resume, void* ctx) {
    s_arbiter_suspend = suspend;
    s_arbiter_resume = resume;
    s_arbiter_ctx = ctx;
}

static void build_encoder_config(dual_encoder_config_t* cfg) {
    memset(cfg, 0, sizeof(*cfg));
    cfg->stream[VIDEO_RTSP_STREAM_MAIN] = (dual_encoder_stream_cfg_t){
        .width = CONFIG_RTSP_CAMERA_WIDTH,
        .height = CONFIG_RTSP_CAMERA_HEIGHT,
        .bitrate = s_params[VIDEO_RTSP_STREAM_MAIN].bitrate,
        .gop = s_params[VIDEO_RTSP_STREAM_MAIN].gop,
        .fps = s_params[VIDEO_RTSP_STREAM_MAIN].fps,
        .qp_min = s_params[VIDEO_RTSP_STREAM_MAIN].qp_min,
        .qp_max = s_params[VIDEO_RTSP_STREAM_MAIN].qp_max,
    };
#if CONFIG_RTSP_SUB_STREAM_ENABLE
    cfg->stream[VIDEO_RTSP_STREAM_SUB] = (dual_encoder_stream_cfg_t){
        .width = CONFIG_RTSP_SUB_STREAM_WIDTH,
        .height = CONFIG_RTSP_SUB_STREAM_HEIGHT,
        .bitrate = s_params[VIDEO_RTSP_STREAM_SUB].bitrate,
        .gop = s_params[VIDEO_RTSP_STREAM_SUB].gop,
        .fps = s_params[VIDEO_RTSP_STREAM_SUB].fps,
        .qp_min = s_params[VIDEO_RTSP_STREAM_SUB].qp_min,
        .qp_max = s_params[VIDEO_RTSP_STREAM_SUB].qp_max,
    };
#endif
}

static TaskHandle_t create_pinned_static(TaskFunction_t fn, const char* name, StackType_t* stack,
                                        StaticTask_t* tcb, BaseType_t core) {
#if CONFIG_FREERTOS_UNICORE
    (void)core;
    return xTaskCreateStatic(fn, name, PIPELINE_STACK, NULL, PIPELINE_PRIO, stack, tcb);
#else
    return xTaskCreateStaticPinnedToCore(fn, name, PIPELINE_STACK, NULL, PIPELINE_PRIO, stack,
                                         tcb, core);
#endif
}

/* ---- Pipeline tasks ----------------------------------------------------- */

static void capture_task(void* arg) {
    (void)arg;
    while (s_pipeline_run) {
        /* Capture as soon as a frame is ready. Pacing belongs at the encoder
         * output: delaying DQBUF here leaves no ready V4L2 buffer and makes
         * every dequeue wait ~40ms for the next sensor frame. */
        uint32_t buf_idx = 0, bytesused = 0;
        int64_t dq_start = esp_timer_get_time();
        esp_err_t dq_ret = camera_dequeue(&s_camera, &buf_idx, &bytesused);
        s_dq_us += (uint32_t)(esp_timer_get_time() - dq_start);
        s_dq_cnt++;
        if (dq_ret != ESP_OK) {
            if (!s_pipeline_run) {
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        if (!s_pipeline_run) {
            (void)camera_enqueue(&s_camera, buf_idx);
            break;
        }
        if (bytesused < s_encoder.in_len[VIDEO_RTSP_STREAM_MAIN] || buf_idx >= PIPELINE_SLOTS) {
            (void)camera_enqueue(&s_camera, buf_idx);
            continue;
        }
        s_cap_frames++;
        uint8_t slot = (uint8_t)buf_idx;
#if CONFIG_RTSP_SUB_STREAM_ENABLE
        if (xQueueSend(s_ppa_q, &slot, pdMS_TO_TICKS(50)) != pdTRUE) {
            s_enc_queue_drops++;
            (void)camera_enqueue(&s_camera, buf_idx);
        }
#else
        /* Single-slot mailbox: keep only the newest frame pending, so a slower
         * encoder never consumes a stale frame while the sensor runs at 30fps.
         * Return the displaced buffer to V4L2 immediately. */
        uint8_t old_slot = 0;
        if (xQueueReceive(s_enc_q, &old_slot, 0) == pdTRUE) {
            (void)camera_enqueue(&s_camera, old_slot);
            s_enc_queue_drops++;
        }
        (void)xQueueOverwrite(s_enc_q, &slot);
#endif
    }
    s_cap_task = NULL;
    vTaskDelete(NULL);
}

#if CONFIG_RTSP_SUB_STREAM_ENABLE
static void ppa_task(void* arg) {
    (void)arg;
    while (s_pipeline_run) {
        uint8_t slot = 0;
        if (xQueueReceive(s_ppa_q, &slot, pdMS_TO_TICKS(100)) != pdTRUE) {
            continue;
        }
        if (!s_pipeline_run) {
            break;
        }
        int64_t ppa_start = esp_timer_get_time();
        esp_err_t ppa_ret = ppa_scaler_scale(s_scaler, s_camera.cap_buffer[slot], s_sub_buf[slot],
                                             s_sub_buf_len[slot]);
        s_ppa_us += (uint32_t)(esp_timer_get_time() - ppa_start);
        if (ppa_ret != ESP_OK) {
            (void)camera_enqueue(&s_camera, slot);
            continue;
        }
        if (xQueueSend(s_enc_q, &slot, pdMS_TO_TICKS(50)) != pdTRUE) {
            s_enc_queue_drops++;
            (void)camera_enqueue(&s_camera, slot);
        }
    }
    s_ppa_task = NULL;
    vTaskDelete(NULL);
}
#endif

static void encode_task(void* arg) {
    (void)arg;
    s_enc_stats_tick = xTaskGetTickCount();
    s_prev_tx_drops = rtsp_server_get_tx_drops();
    rtsp_tx_stats_t tx0;
    rtsp_server_get_tx_stats(&tx0);
    s_prev_tx_ovf = tx0.overflows;
    s_prev_tx_slow = tx0.slow_frames;
    s_prev_rtp_fails = rtp_send_fail_count();
    while (s_pipeline_run) {
        uint8_t slot = 0;
        if (xQueueReceive(s_enc_q, &slot, pdMS_TO_TICKS(100)) != pdTRUE) {
            continue;
        }
        if (!s_pipeline_run) {
            break;
        }

        /* Apply parameter changes only at a frame boundary, never from an RTSP task. */
        dual_encoder_pending_t pending;
        video_rtsp_enc_params_t params[VIDEO_RTSP_STREAM_COUNT];
        xSemaphoreTake(s_params_mutex, portMAX_DELAY);
        pending = s_pending;
        memset(&s_pending, 0, sizeof(s_pending));
        memcpy(params, s_params, sizeof(params));
        xSemaphoreGive(s_params_mutex);
        if (pending.bitrate[0] || pending.gop[0] || pending.fps[0] || pending.force_idr
#if CONFIG_RTSP_SUB_STREAM_ENABLE
            || pending.bitrate[1] || pending.gop[1] || pending.fps[1]
#endif
        ) {
            (void)dual_encoder_apply_pending(&s_encoder, &pending, params);
            if (pending.fps[0]
#if CONFIG_RTSP_SUB_STREAM_ENABLE
                || pending.fps[1]
#endif
            ) {
                rtsp_server_set_fps(params[VIDEO_RTSP_STREAM_MAIN].fps);
            }
        }

        /* Wall-clock pacing at the encoder output. h264_rc.c computes
         * bits_per_frame = bitrate / fps; pacing keeps the output cadence
         * aligned with the configured frame rate. */
        uint8_t target_fps = s_capture_fps ? s_capture_fps : 30;
        int64_t period_us = 1000000 / target_fps;
        int64_t now_us = esp_timer_get_time();
        if (s_next_enc_us == 0 || s_next_enc_us < now_us - period_us) {
            s_next_enc_us = now_us;
        }
        int64_t wait_us = s_next_enc_us - now_us;
        if (wait_us > 0) {
            vTaskDelay(pdMS_TO_TICKS(wait_us / 1000));
        }
        s_next_enc_us += period_us;
        if (!s_pipeline_run) {
            (void)camera_enqueue(&s_camera, slot);
            break;
        }

        /* V4L2 DMA wrote the main frame; drop stale CPU cache lines once per
         * slot before the encoder's first read (the encoder is DMA, so later
         * frames do not need a per-frame invalidate). */
        if (!s_slot_cache_synced[slot]) {
            ppa_scaler_invalidate_cache(s_camera.cap_buffer[slot],
                                        s_encoder.in_len[VIDEO_RTSP_STREAM_MAIN]);
            s_slot_cache_synced[slot] = true;
        }

        uint32_t len0 = 0, len1 = 0;
        int64_t enc_start = esp_timer_get_time();
        esp_err_t ret = dual_encoder_encode_pair(&s_encoder, s_camera.cap_buffer[slot],
#if CONFIG_RTSP_SUB_STREAM_ENABLE
                                                 s_sub_buf[slot],
#else
                                                 NULL,
#endif
                                                 &len0, &len1);
        uint32_t frame_enc_us = (uint32_t)(esp_timer_get_time() - enc_start);
        s_enc_us += frame_enc_us;
        if (frame_enc_us < s_enc_min_us) {
            s_enc_min_us = frame_enc_us;
        }
        if (frame_enc_us > s_enc_max_us) {
            s_enc_max_us = frame_enc_us;
        }
        (void)camera_enqueue(&s_camera, slot);

        if (ret != ESP_OK) {
            continue;
        }
        const uint8_t *out0 = NULL;
        uint32_t cap0 = 0;
        dual_encoder_get_output(&s_encoder, VIDEO_RTSP_STREAM_MAIN, &out0, &cap0);
        if (len0 > 0) {
            s_enc_frames++;
            s_enc_bytes[VIDEO_RTSP_STREAM_MAIN] += len0;
            rtsp_server_broadcast_h264(RTSP_STREAM_MAIN, out0, len0);
        }
#if CONFIG_RTSP_SUB_STREAM_ENABLE
        const uint8_t *out1 = NULL;
        uint32_t cap1 = 0;
        dual_encoder_get_output(&s_encoder, VIDEO_RTSP_STREAM_SUB, &out1, &cap1);
        if (len1 > 0) {
            s_enc_bytes[VIDEO_RTSP_STREAM_SUB] += len1;
            rtsp_server_broadcast_h264(RTSP_STREAM_SUB, out1, len1);
        }
#endif
        TickType_t now = xTaskGetTickCount();
        uint32_t elapsed_ms = pdTICKS_TO_MS(now - s_enc_stats_tick);
        if (elapsed_ms >= ENC_STATS_INTERVAL_MS) {
            uint32_t frames = s_enc_frames;
            uint32_t cap_frames = s_cap_frames;
            uint32_t dq_us = s_dq_us;
            uint32_t dq_cnt = s_dq_cnt;
            uint32_t ppa_us = s_ppa_us;
            uint32_t enc_us = s_enc_us;
            uint32_t enc_min_us = s_enc_min_us;
            uint32_t enc_max_us = s_enc_max_us;
            uint32_t bytes0 = s_enc_bytes[VIDEO_RTSP_STREAM_MAIN];
            uint32_t bytes1 = 0;
            uint32_t sub_enc_us = 0;
#if CONFIG_RTSP_SUB_STREAM_ENABLE
            bytes1 = s_enc_bytes[VIDEO_RTSP_STREAM_SUB];
            sub_enc_us = s_encoder.enc_us[VIDEO_RTSP_STREAM_SUB];
#endif
            uint32_t qdrop = s_enc_queue_drops;
            uint32_t tx_drops = rtsp_server_get_tx_drops();
            rtsp_tx_stats_t txs;
            rtsp_server_get_tx_stats(&txs);
            uint32_t rtp_fails = rtp_send_fail_count();
            uint32_t csync_calls = 0;
            uint32_t csync_us = h264_cache_wrap_take_us(&csync_calls);
            s_enc_frames = 0;
            s_cap_frames = 0;
            s_dq_us = 0;
            s_dq_cnt = 0;
            s_ppa_us = 0;
            s_enc_us = 0;
            s_enc_min_us = UINT32_MAX;
            s_enc_max_us = 0;
            s_enc_bytes[VIDEO_RTSP_STREAM_MAIN] = 0;
#if CONFIG_RTSP_SUB_STREAM_ENABLE
            s_enc_bytes[VIDEO_RTSP_STREAM_SUB] = 0;
#endif
            s_enc_queue_drops = 0;
            s_enc_stats_tick = now;
            float sec = elapsed_ms / 1000.0f;
            float div = frames ? (float)frames : 1.0f;
            ESP_LOGI(TAG,
                     "enc stats: cap=%.1f dq=%.1fms fps=%.1f main=%.0fkbps (avg=%luB) sub=%.0fkbps "
                     "ppa=%.1fms enc=%.1fms (min=%.1f max=%.1f last=%.1f) csync=%.2fms sub_enc=%.1f "
                     "qdrop=%lu txdrop=%lu txovf=%lu txslow=%lu txmax=%.1fms rtp_fail=%lu/%lu",
                     cap_frames / sec, dq_cnt ? dq_us / 1000.0f / dq_cnt : 0.0f,
                     frames / sec, bytes0 * 8.0f / 1000.0f / sec,
                     frames ? (unsigned long)(bytes0 / frames) : 0UL, bytes1 * 8.0f / 1000.0f / sec,
                     ppa_us / 1000.0f / div, enc_us / 1000.0f / div,
                     enc_min_us == UINT32_MAX ? 0.0f : enc_min_us / 1000.0f,
                     enc_max_us / 1000.0f,
                     s_encoder.enc_us[VIDEO_RTSP_STREAM_MAIN] / 1000.0f,
                     csync_us / 1000.0f / div,
                     sub_enc_us / 1000.0f, (unsigned long)qdrop,
                     (unsigned long)(tx_drops - s_prev_tx_drops),
                     (unsigned long)(txs.overflows - s_prev_tx_ovf),
                     (unsigned long)(txs.slow_frames - s_prev_tx_slow), txs.max_send_us / 1000.0f,
                     (unsigned long)(rtp_fails - s_prev_rtp_fails), (unsigned long)rtp_fails);
            s_prev_tx_drops = tx_drops;
            s_prev_tx_ovf = txs.overflows;
            s_prev_tx_slow = txs.slow_frames;
            s_prev_rtp_fails = rtp_fails;
        }
    }
    s_enc_task = NULL;
    vTaskDelete(NULL);
}

/* ---- Pipeline lifecycle ------------------------------------------------- */

static void pipeline_start(void) {
    xSemaphoreTake(s_pipeline_mutex, portMAX_DELAY);
    if (s_pipeline_run
#if CONFIG_RTSP_SUB_STREAM_ENABLE
        || !s_scaler
#endif
    ) {
        xSemaphoreGive(s_pipeline_mutex);
        return;
    }

    if (dual_encoder_open(&s_encoder) != ESP_OK) {
        xSemaphoreGive(s_pipeline_mutex);
        return;
    }

    video_rtsp_camera_lock();
    if (s_arbiter_suspend && s_arbiter_suspend(s_arbiter_ctx) != ESP_OK) {
        video_rtsp_camera_unlock();
        dual_encoder_close(&s_encoder);
        xSemaphoreGive(s_pipeline_mutex);
        return;
    }
    if (s_camera.cap_fd < 0) {
        esp_err_t ret = camera_open(&s_camera);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "camera_open failed: %s", esp_err_to_name(ret));
            if (s_arbiter_resume) {
                (void)s_arbiter_resume(s_arbiter_ctx);
            }
            video_rtsp_camera_unlock();
            dual_encoder_close(&s_encoder);
            xSemaphoreGive(s_pipeline_mutex);
            return;
        }
    }
    /* Retry camera_start once on S_FMT failure. On a fresh boot the CSI
     * device may be in a dirty state left by the EspVideo capture selftest
     * (or a previous session that did not fully release it). Observed in the
     * field: first PLAY fails with "S_FMT failed" while a close+reopen a
     * moment later succeeds — VLC then sees a multi-second black screen
     * until the user reconnects. Close the device, wait for the driver to
     * quiesce, re-open, and start again. */
    esp_err_t ret = camera_start(&s_camera, CONFIG_RTSP_CAMERA_WIDTH, CONFIG_RTSP_CAMERA_HEIGHT,
                                 V4L2_PIX_FMT_YUV420);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "camera_start first attempt failed (%s); closing device and retrying",
                 esp_err_to_name(ret));
        camera_close(&s_camera);
        vTaskDelay(pdMS_TO_TICKS(100));
        ret = camera_open(&s_camera);
        if (ret == ESP_OK) {
            ret = camera_start(&s_camera, CONFIG_RTSP_CAMERA_WIDTH, CONFIG_RTSP_CAMERA_HEIGHT,
                               V4L2_PIX_FMT_YUV420);
        }
    }
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "camera_start failed after retry: %s", esp_err_to_name(ret));
        camera_close(&s_camera);
        if (s_arbiter_resume) {
            (void)s_arbiter_resume(s_arbiter_ctx);
        }
        video_rtsp_camera_unlock();
        dual_encoder_close(&s_encoder);
        xSemaphoreGive(s_pipeline_mutex);
        return;
    }
    video_rtsp_camera_unlock();

    s_enc_frames = 0;
    s_cap_frames = 0;
    s_dq_us = 0;
    s_dq_cnt = 0;
    s_ppa_us = 0;
    s_enc_us = 0;
    s_enc_min_us = UINT32_MAX;
    s_enc_max_us = 0;
    memset(s_enc_bytes, 0, sizeof(s_enc_bytes));
    s_enc_queue_drops = 0;
    memset(s_slot_cache_synced, 0, sizeof(s_slot_cache_synced));
    s_pipeline_run = true;
    s_next_enc_us = 0;
    if (alloc_pipeline_stacks() != pdPASS ||
        !(s_cap_task = create_pinned_static(capture_task, "rtsp_cap", s_cap_stack, &s_cap_tcb, 1)) ||
#if CONFIG_RTSP_SUB_STREAM_ENABLE
        !(s_ppa_task = create_pinned_static(ppa_task, "rtsp_ppa", s_ppa_stack, &s_ppa_tcb, 1)) ||
#endif
        !(s_enc_task = create_pinned_static(encode_task, "rtsp_enc", s_enc_stack, &s_enc_tcb, 1))) {
        ESP_LOGE(TAG, "pipeline task create failed");
        s_pipeline_run = false;
        while (s_cap_task
#if CONFIG_RTSP_SUB_STREAM_ENABLE
               || s_ppa_task
#endif
               || s_enc_task) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        video_rtsp_camera_lock();
        (void)camera_stop(&s_camera);
        (void)camera_close(&s_camera);
        if (s_arbiter_resume) {
            (void)s_arbiter_resume(s_arbiter_ctx);
        }
        video_rtsp_camera_unlock();
        dual_encoder_close(&s_encoder);
        xSemaphoreGive(s_pipeline_mutex);
        return;
    }

#if CONFIG_RTSP_SUB_STREAM_ENABLE
    ESP_LOGI(TAG, "Dual-stream pipeline started (%dx%d + %dx%d @%ufps)", CONFIG_RTSP_CAMERA_WIDTH,
             CONFIG_RTSP_CAMERA_HEIGHT, CONFIG_RTSP_SUB_STREAM_WIDTH, CONFIG_RTSP_SUB_STREAM_HEIGHT,
             s_params[VIDEO_RTSP_STREAM_MAIN].fps);
#else
    ESP_LOGI(TAG, "Single-stream pipeline started (%dx%d @%ufps)", CONFIG_RTSP_CAMERA_WIDTH,
             CONFIG_RTSP_CAMERA_HEIGHT, s_params[VIDEO_RTSP_STREAM_MAIN].fps);
#endif
    xSemaphoreGive(s_pipeline_mutex);
}

static void pipeline_stop(void) {
    xSemaphoreTake(s_pipeline_mutex, portMAX_DELAY);
    if (!s_pipeline_run) {
        xSemaphoreGive(s_pipeline_mutex);
        return;
    }
    s_pipeline_run = false;

    /* STREAMOFF unblocks VIDIOC_DQBUF in capture_task immediately, while the
     * buffers stay mapped. Wait for tasks to observe s_pipeline_run=false and
     * exit BEFORE releasing the camera: encode_task may still be using the
     * current frame buffer in a hardware encode. */
    video_rtsp_camera_lock();
    (void)camera_streamoff(&s_camera);
    video_rtsp_camera_unlock();

    while (s_cap_task
#if CONFIG_RTSP_SUB_STREAM_ENABLE
           || s_ppa_task
#endif
           || s_enc_task) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    video_rtsp_camera_lock();
    (void)camera_stop(&s_camera);
    (void)camera_close(&s_camera);
    if (s_arbiter_resume) {
        (void)s_arbiter_resume(s_arbiter_ctx);
    }
    video_rtsp_camera_unlock();
    uint8_t slot = 0;
#if CONFIG_RTSP_SUB_STREAM_ENABLE
    while (xQueueReceive(s_ppa_q, &slot, 0) == pdTRUE) {
    }
#endif
    while (xQueueReceive(s_enc_q, &slot, 0) == pdTRUE) {
    }

    dual_encoder_close(&s_encoder);
    ESP_LOGI(TAG, "RTSP pipeline stopped");
    xSemaphoreGive(s_pipeline_mutex);
}

static void on_playing_changed(void* ctx, bool playing) {
    (void)ctx;
    ESP_LOGI(TAG, "playing changed: %s (s_pipeline_run=%d)", playing ? "YES" : "NO", s_pipeline_run);
    if (playing) {
        pipeline_start();
    } else {
        pipeline_stop();
    }
}

esp_err_t video_rtsp_get_params(uint8_t stream, video_rtsp_enc_params_t* out) {
    if (stream >= VIDEO_RTSP_STREAM_COUNT || !out || !s_params_mutex) {
        return ESP_ERR_INVALID_ARG;
    }
    xSemaphoreTake(s_params_mutex, portMAX_DELAY);
    *out = s_params[stream];
    xSemaphoreGive(s_params_mutex);
    return ESP_OK;
}

esp_err_t video_rtsp_set_params(uint8_t stream, const video_rtsp_enc_params_t* in, bool persist) {
    if (stream >= VIDEO_RTSP_STREAM_COUNT || !in || !video_rtsp_params_validate(in) ||
        !s_params_mutex) {
        return ESP_ERR_INVALID_ARG;
    }
    xSemaphoreTake(s_params_mutex, portMAX_DELAY);
    /* Idle presets are allowed when no client is PLAYING: updating s_params[]
     * (and persisting to NVS) is enough because build_encoder_config() reads
     * s_params[] when the pipeline next starts. Runtime pending flags and
     * reconfiguration are only meaningful while the pipeline is running. */
    const bool running = s_pipeline_run;
    const video_rtsp_enc_params_t old = s_params[stream];
    const bool gop_changed = (in->gop != s_params[VIDEO_RTSP_STREAM_MAIN].gop);
    s_params[stream] = *in;
    if (gop_changed) {
        /* Dual hardware encoder shares one GOP across both streams. */
        s_params[VIDEO_RTSP_STREAM_MAIN].gop = in->gop;
#if CONFIG_RTSP_SUB_STREAM_ENABLE
        s_params[VIDEO_RTSP_STREAM_SUB].gop = in->gop;
#endif
    }
    if (running) {
        if (gop_changed) {
            s_pending.gop[VIDEO_RTSP_STREAM_MAIN] = true;
#if CONFIG_RTSP_SUB_STREAM_ENABLE
            s_pending.gop[VIDEO_RTSP_STREAM_SUB] = true;
#endif
        }
        if (in->bitrate != old.bitrate) {
            s_pending.bitrate[stream] = true;
        }
        if (in->fps != old.fps) {
            s_pending.fps[stream] = true;
            /* New fps rebuilds SPS/PPS (VUI timing); force an IDR so the updated
             * parameter sets are sent in-band immediately instead of at the next
             * natural keyframe (up to one GOP later). */
            s_pending.force_idr = true;
        }
        if (in->qp_min != old.qp_min || in->qp_max != old.qp_max) {
            s_reconfigure_pending = true;
        }
    }
    if (stream == VIDEO_RTSP_STREAM_MAIN && in->fps != old.fps) {
        s_capture_fps = in->fps;
    }
    video_rtsp_enc_params_t snapshot[VIDEO_RTSP_STREAM_COUNT];
    memcpy(snapshot, s_params, sizeof(snapshot));
    xSemaphoreGive(s_params_mutex);

    if (persist) {
        return video_rtsp_params_save(snapshot);
    }
    return ESP_OK;
}

esp_err_t video_rtsp_force_idr(void) {
    if (!s_params_mutex) {
        return ESP_ERR_INVALID_STATE;
    }
    /* Set the flag unconditionally: handle_play() may run before
     * pipeline_start() (on_playing_changed is notified after the mutex is
     * released). When the pipeline later starts, encode_task() picks this up
     * and forces the first encoded pair to IDR — mirroring the UVC project,
     * whose fresh encoder_start() naturally emits an IDR as its very first
     * frame. Without this, a new RTSP client waits up to one full GOP
     * (~333ms at GOP=10/30fps, longer under WiFi loss) for a keyframe,
     * which the user sees as several seconds of black screen. */
    xSemaphoreTake(s_params_mutex, portMAX_DELAY);
    s_pending.force_idr = true;
    xSemaphoreGive(s_params_mutex);
    return ESP_OK;
}

esp_err_t video_rtsp_reconfigure(void) {
    if (!s_started || !s_params_mutex) {
        return ESP_ERR_INVALID_STATE;
    }
    const bool was_running = s_pipeline_run;
    if (was_running) {
        pipeline_stop();
    }

    dual_encoder_config_t cfg;
    xSemaphoreTake(s_params_mutex, portMAX_DELAY);
    build_encoder_config(&cfg);
    bool had_static_change = s_reconfigure_pending;
    s_reconfigure_pending = false;
    memset(&s_pending, 0, sizeof(s_pending));
    xSemaphoreGive(s_params_mutex);

    dual_encoder_deinit(&s_encoder);
    esp_err_t ret = dual_encoder_init(&cfg, &s_encoder);
    if (ret != ESP_OK) {
        return ret;
    }
    if (was_running) {
        pipeline_start();
    }
    ESP_LOGI(TAG, "Dual encoder reconfigured (static change=%d)", had_static_change);
    return ESP_OK;
}

static const rtsp_param_handlers_t s_param_handlers = {
    .get_params = video_rtsp_get_params,
    .set_params = video_rtsp_set_params,
    .force_idr = video_rtsp_force_idr,
};

esp_err_t video_rtsp_start(i2c_master_bus_handle_t i2c_bus) {
    if (s_started) {
        return ESP_OK;
    }
    if (!s_camera_lock) {
        s_camera_lock = xSemaphoreCreateMutex();
        s_pipeline_mutex = xSemaphoreCreateMutex();
        s_params_mutex = xSemaphoreCreateMutex();
    }
    ESP_RETURN_ON_FALSE(s_camera_lock && s_pipeline_mutex && s_params_mutex, ESP_ERR_NO_MEM, TAG,
                        "mutex create failed");

    (void)video_rtsp_params_load(s_params);
    s_capture_fps = s_params[VIDEO_RTSP_STREAM_MAIN].fps;
    memset(&s_pending, 0, sizeof(s_pending));
    s_reconfigure_pending = false;

    /* Print effective encoder parameters (Kconfig defaults + NVS overrides)
     * and the sub-stream switch so startup logs show what was actually built. */
#if CONFIG_RTSP_SUB_STREAM_ENABLE
    ESP_LOGI(TAG,
             "Encoder params: sub=ON main=%dx%d %lubps gop=%u fps=%u qp=%u-%u | "
             "sub=%dx%d %lubps gop=%u fps=%u qp=%u-%u",
             CONFIG_RTSP_CAMERA_WIDTH, CONFIG_RTSP_CAMERA_HEIGHT,
             (unsigned long)s_params[VIDEO_RTSP_STREAM_MAIN].bitrate,
             s_params[VIDEO_RTSP_STREAM_MAIN].gop, s_params[VIDEO_RTSP_STREAM_MAIN].fps,
             s_params[VIDEO_RTSP_STREAM_MAIN].qp_min, s_params[VIDEO_RTSP_STREAM_MAIN].qp_max,
             CONFIG_RTSP_SUB_STREAM_WIDTH, CONFIG_RTSP_SUB_STREAM_HEIGHT,
             (unsigned long)s_params[VIDEO_RTSP_STREAM_SUB].bitrate,
             s_params[VIDEO_RTSP_STREAM_SUB].gop, s_params[VIDEO_RTSP_STREAM_SUB].fps,
             s_params[VIDEO_RTSP_STREAM_SUB].qp_min, s_params[VIDEO_RTSP_STREAM_SUB].qp_max);
#else
    ESP_LOGI(TAG, "Encoder params: sub=OFF main=%dx%d %lubps gop=%u fps=%u qp=%u-%u",
             CONFIG_RTSP_CAMERA_WIDTH, CONFIG_RTSP_CAMERA_HEIGHT,
             (unsigned long)s_params[VIDEO_RTSP_STREAM_MAIN].bitrate,
             s_params[VIDEO_RTSP_STREAM_MAIN].gop, s_params[VIDEO_RTSP_STREAM_MAIN].fps,
             s_params[VIDEO_RTSP_STREAM_MAIN].qp_min, s_params[VIDEO_RTSP_STREAM_MAIN].qp_max);
#endif

    /* Zero-initialised statics have cap_fd=0 (stdin), not -1. The
     * pipeline_start() guard `if (s_camera.cap_fd < 0)` would then skip
     * camera_open() and try VIDIOC_S_FMT on fd 0 — which always fails on a
     * fresh boot. Initialise it to -1 so the first open() actually runs. */
    s_camera.cap_fd = -1;

    esp_err_t ret = camera_pipeline_init(i2c_bus);
    ESP_RETURN_ON_ERROR(ret, TAG, "camera_pipeline_init failed");

#if CONFIG_RTSP_SUB_STREAM_ENABLE
    ppa_scaler_config_t scaler_cfg = {
        .src_width = CONFIG_RTSP_CAMERA_WIDTH,
        .src_height = CONFIG_RTSP_CAMERA_HEIGHT,
        .dst_width = CONFIG_RTSP_SUB_STREAM_WIDTH,
        .dst_height = CONFIG_RTSP_SUB_STREAM_HEIGHT,
    };
    ret = ppa_scaler_init(&scaler_cfg, &s_scaler);
    ESP_RETURN_ON_ERROR(ret, TAG, "ppa_scaler_init failed");
#endif

    dual_encoder_config_t enc_cfg;
    build_encoder_config(&enc_cfg);
    ret = dual_encoder_init(&enc_cfg, &s_encoder);
    if (ret != ESP_OK) {
#if CONFIG_RTSP_SUB_STREAM_ENABLE
        ppa_scaler_deinit(s_scaler);
        s_scaler = NULL;
#endif
        return ret;
    }

#if CONFIG_RTSP_SUB_STREAM_ENABLE
    for (int i = 0; i < PIPELINE_SLOTS; i++) {
        uint32_t need =
            (uint32_t)CONFIG_RTSP_SUB_STREAM_WIDTH * CONFIG_RTSP_SUB_STREAM_HEIGHT * 3 / 2;
        s_sub_buf[i] = esp_h264_aligned_calloc(16, 1, need, &s_sub_buf_len[i], ESP_H264_MEM_SPIRAM);
        if (!s_sub_buf[i]) {
            s_sub_buf[i] =
                esp_h264_aligned_calloc(16, 1, need, &s_sub_buf_len[i], ESP_H264_MEM_INTERNAL_DMA);
        }
        if (!s_sub_buf[i]) {
            ESP_LOGE(TAG, "sub frame buffer %d alloc failed", i);
            ret = ESP_ERR_NO_MEM;
            goto cleanup;
        }
    }

    s_ppa_q = xQueueCreate(PIPELINE_SLOTS, sizeof(uint8_t));
#endif
#if CONFIG_RTSP_SUB_STREAM_ENABLE
    s_enc_q = xQueueCreate(PIPELINE_SLOTS, sizeof(uint8_t));
#else
    s_enc_q = xQueueCreate(1, sizeof(uint8_t));
#endif
    if (!s_enc_q
#if CONFIG_RTSP_SUB_STREAM_ENABLE
        || !s_ppa_q
#endif
    ) {
        ret = ESP_ERR_NO_MEM;
        goto cleanup;
    }

    /* RTSP server state only — the TCP listener is not started here.
     * We wait for the board to call video_rtsp_on_network_ready() after
     * getting an IP, so socket() never runs before the lwIP tcpip mbox
     * is initialized (otherwise "Invalid mbox" asserts and reboots). */
    ret = rtsp_server_start(on_playing_changed, &s_param_handlers, NULL);
    if (ret != ESP_OK) {
        goto cleanup;
    }

    s_started = true;
    ESP_LOGI(TAG, "RTSP video resources initialized; waiting for network ready");
    return ESP_OK;

cleanup:
#if CONFIG_RTSP_SUB_STREAM_ENABLE
    if (s_ppa_q) {
        vQueueDelete(s_ppa_q);
        s_ppa_q = NULL;
    }
    for (int i = 0; i < PIPELINE_SLOTS; i++) {
        if (s_sub_buf[i]) {
            esp_h264_free(s_sub_buf[i]);
            s_sub_buf[i] = NULL;
        }
    }
#endif
    if (s_enc_q) {
        vQueueDelete(s_enc_q);
        s_enc_q = NULL;
    }
    dual_encoder_deinit(&s_encoder);
#if CONFIG_RTSP_SUB_STREAM_ENABLE
    ppa_scaler_deinit(s_scaler);
    s_scaler = NULL;
#endif
    return ret;
}

esp_err_t video_rtsp_on_network_ready(void) {
    if (!s_started) {
        /* video_rtsp_start() was never called; nothing to do. */
        return ESP_ERR_INVALID_STATE;
    }
    return rtsp_server_listen();
}

/* ---------------------------------------------------------------------------
 * CPU usage monitor (ported from esp32p4-uvc-video/main/perf_monitor.c)
 *
 * Per-core CPU usage = 1 - (IDLE task runtime delta / total runtime delta).
 * IDLE0 / IDLE1 are pinned to core 0 / core 1 respectively, so their runtime
 * deltas directly reflect each core's idle time.
 * ------------------------------------------------------------------------- */

#define PERF_INTERVAL_MS 10000
#define PERF_MAX_TASKS 40
#define PERF_TASK_STACK 4096

#if configGENERATE_RUN_TIME_STATS
static uint32_t s_prev_idle0_runtime;
static uint32_t s_prev_idle1_runtime;
static uint32_t s_prev_total_runtime;
#endif

static void log_cpu_usage(void) {
#if configGENERATE_RUN_TIME_STATS
    TaskStatus_t* tasks = malloc(PERF_MAX_TASKS * sizeof(TaskStatus_t));
    if (!tasks) {
        return;
    }

    uint32_t total_runtime;
    UBaseType_t count = uxTaskGetSystemState(tasks, PERF_MAX_TASKS, &total_runtime);

    uint32_t idle0_rt = 0, idle1_rt = 0;
    for (UBaseType_t i = 0; i < count; i++) {
        if (strcmp(tasks[i].pcTaskName, "IDLE0") == 0) {
            idle0_rt = tasks[i].ulRunTimeCounter;
        } else if (strcmp(tasks[i].pcTaskName, "IDLE1") == 0) {
            idle1_rt = tasks[i].ulRunTimeCounter;
        }
    }

    uint32_t dt = total_runtime - s_prev_total_runtime;
    if (dt > 0) {
        float cpu0 = 100.0f * (1.0f - (float)(idle0_rt - s_prev_idle0_runtime) / dt);
        float cpu1 = 100.0f * (1.0f - (float)(idle1_rt - s_prev_idle1_runtime) / dt);
        /* Clamp to [0, 100] — small timing races can cause slight negatives. */
        if (cpu0 < 0)
            cpu0 = 0;
        if (cpu1 < 0)
            cpu1 = 0;
        ESP_LOGI(TAG, "CPU: core0=%.1f%% | core1=%.1f%%", cpu0, cpu1);

        /* Heap health: internal SRAM vs PSRAM free space. Internal SRAM
         * (~340KB freely mallocable after 100KB DMA reserve) is the scarce
         * resource — audio engine, lwIP and RPC all draw from it. */
        size_t free_internal = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
        size_t free_psram = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
        size_t largest_internal = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
        ESP_LOGI(TAG, "Heap: internal=%dKB free (largest=%dKB) | psram=%dKB free",
                 (int)(free_internal / 1024), (int)(largest_internal / 1024),
                 (int)(free_psram / 1024));

        /* Log top 5 non-IDLE tasks by runtime delta to identify CPU hogs. */
        /* Simple selection sort: find top 5 by runtime delta. */
        for (int rank = 0; rank < 5; rank++) {
            uint32_t best_rt = 0;
            int best_idx = -1;
            for (UBaseType_t i = 0; i < count; i++) {
                if (tasks[i].ulRunTimeCounter <= 0)
                    continue;
                if (strcmp(tasks[i].pcTaskName, "IDLE0") == 0 ||
                    strcmp(tasks[i].pcTaskName, "IDLE1") == 0)
                    continue;
                if (tasks[i].ulRunTimeCounter > best_rt) {
                    best_rt = tasks[i].ulRunTimeCounter;
                    best_idx = i;
                }
            }
            if (best_idx < 0)
                break;
            ESP_LOGI(TAG, "  #%d %-16s core=%d runtime=%lu", rank + 1,
                     tasks[best_idx].pcTaskName, tasks[best_idx].xCoreID,
                     (unsigned long)tasks[best_idx].ulRunTimeCounter);
            tasks[best_idx].ulRunTimeCounter = 0;  /* remove from pool */
        }
    }

    s_prev_idle0_runtime = idle0_rt;
    s_prev_idle1_runtime = idle1_rt;
    s_prev_total_runtime = total_runtime;

    free(tasks);
#else
    ESP_LOGI(TAG, "CPU: runtime stats not enabled");
#endif
}

static void perf_monitor_task(void* arg) {
    (void)arg;

    /* Let the system settle before first report. */
    vTaskDelay(pdMS_TO_TICKS(3000));

    /* Prime the snapshot so first delta is meaningful. */
#if configGENERATE_RUN_TIME_STATS
    {
        TaskStatus_t* tasks = malloc(PERF_MAX_TASKS * sizeof(TaskStatus_t));
        if (tasks) {
            uint32_t total;
            UBaseType_t count = uxTaskGetSystemState(tasks, PERF_MAX_TASKS, &total);
            for (UBaseType_t i = 0; i < count; i++) {
                if (strcmp(tasks[i].pcTaskName, "IDLE0") == 0) {
                    s_prev_idle0_runtime = tasks[i].ulRunTimeCounter;
                } else if (strcmp(tasks[i].pcTaskName, "IDLE1") == 0) {
                    s_prev_idle1_runtime = tasks[i].ulRunTimeCounter;
                }
            }
            s_prev_total_runtime = total;
            free(tasks);
        }
    }
#endif

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(PERF_INTERVAL_MS));
        ESP_LOGI(TAG, "========== Performance Report ==========");
        log_cpu_usage();
    }
}

esp_err_t video_rtsp_perf_monitor_start(void) {
    /* Perf monitor only logs once per 5s; a PSRAM stack is fine and saves
     * 4KB of internal SRAM. */
    static StaticTask_t perf_tcb;
    StackType_t* perf_stack =
        heap_caps_malloc(PERF_TASK_STACK * sizeof(StackType_t), MALLOC_CAP_SPIRAM);
    if (!perf_stack) {
        return ESP_FAIL;
    }
    (void)xTaskCreateStatic(perf_monitor_task, "rtsp_perf", PERF_TASK_STACK, NULL, 1, perf_stack,
                            &perf_tcb);
    ESP_LOGI(TAG, "Performance monitor started (interval=%ds)", PERF_INTERVAL_MS / 1000);
    return ESP_OK;
}
