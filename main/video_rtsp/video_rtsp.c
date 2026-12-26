/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * RTSP dual-stream video pipeline:
 *   /dev/video0 (YUV420 1280x960)
 *     -> PPA SRM hardware scale 0.5x (640x480)
 *     -> dual hardware H.264 process_one(0), process_one(1)
 *     -> rtsp_server_broadcast_h264(stream)
 *
 * The pipeline runs only while at least one RTSP client is PLAYING.
 */

#include "video_rtsp.h"
#include <string.h>
#include "camera_pipeline.h"
#include "dual_encoder_manager.h"
#include "esp_check.h"
#include "esp_h264_alloc.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "linux/videodev2.h"
#include "ppa_scaler.h"
#include "rtsp_server.h"

static const char* TAG = "video_rtsp";

#define PIPELINE_SLOTS CAM_BUFFER_COUNT
#define PIPELINE_PRIO 6
#define PIPELINE_STACK 8192

_Static_assert(PIPELINE_SLOTS == 2, "Camera and PPA slot counts must match");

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
static ppa_scaler_handle_t s_scaler;
static dual_encoder_t s_encoder;
static uint8_t* s_sub_buf[PIPELINE_SLOTS];
static uint32_t s_sub_buf_len[PIPELINE_SLOTS];
static QueueHandle_t s_ppa_q;
static QueueHandle_t s_enc_q;

static volatile bool s_pipeline_run;
static bool s_started;
static TaskHandle_t s_cap_task;
static TaskHandle_t s_ppa_task;
static TaskHandle_t s_enc_task;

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
    cfg->stream[VIDEO_RTSP_STREAM_SUB] = (dual_encoder_stream_cfg_t){
        .width = CONFIG_RTSP_SUB_STREAM_WIDTH,
        .height = CONFIG_RTSP_SUB_STREAM_HEIGHT,
        .bitrate = s_params[VIDEO_RTSP_STREAM_SUB].bitrate,
        .gop = s_params[VIDEO_RTSP_STREAM_SUB].gop,
        .fps = s_params[VIDEO_RTSP_STREAM_SUB].fps,
        .qp_min = s_params[VIDEO_RTSP_STREAM_SUB].qp_min,
        .qp_max = s_params[VIDEO_RTSP_STREAM_SUB].qp_max,
    };
}

static BaseType_t create_pinned(TaskFunction_t fn, const char* name, TaskHandle_t* out,
                                BaseType_t core) {
#if CONFIG_FREERTOS_UNICORE
    (void)core;
    return xTaskCreate(fn, name, PIPELINE_STACK, NULL, PIPELINE_PRIO, out);
#else
    return xTaskCreatePinnedToCore(fn, name, PIPELINE_STACK, NULL, PIPELINE_PRIO, out, core);
#endif
}

/* ---- Pipeline tasks ----------------------------------------------------- */

static void capture_task(void* arg) {
    (void)arg;
    while (s_pipeline_run) {
        uint32_t buf_idx = 0, bytesused = 0;
        if (camera_dequeue(&s_camera, &buf_idx, &bytesused) != ESP_OK) {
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
        uint8_t slot = (uint8_t)buf_idx;
        if (xQueueSend(s_ppa_q, &slot, pdMS_TO_TICKS(50)) != pdTRUE) {
            (void)camera_enqueue(&s_camera, buf_idx);
        }
    }
    s_cap_task = NULL;
    vTaskDelete(NULL);
}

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
        if (ppa_scaler_scale(s_scaler, s_camera.cap_buffer[slot], s_sub_buf[slot],
                             s_sub_buf_len[slot]) != ESP_OK) {
            (void)camera_enqueue(&s_camera, slot);
            continue;
        }
        if (xQueueSend(s_enc_q, &slot, pdMS_TO_TICKS(50)) != pdTRUE) {
            (void)camera_enqueue(&s_camera, slot);
        }
    }
    s_ppa_task = NULL;
    vTaskDelete(NULL);
}

static void encode_task(void* arg) {
    (void)arg;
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
        if (pending.bitrate[0] || pending.bitrate[1] || pending.gop[0] || pending.gop[1] ||
            pending.fps[0] || pending.fps[1] || pending.force_idr) {
            (void)dual_encoder_apply_pending(&s_encoder, &pending, params);
            if (pending.fps[0] || pending.fps[1]) {
                rtsp_server_set_fps(params[VIDEO_RTSP_STREAM_MAIN].fps);
            }
        }

        /* V4L2 DMA wrote the main frame; invalidate before the encoder reads it. */
        ppa_scaler_invalidate_cache(s_camera.cap_buffer[slot],
                                    s_encoder.in_len[VIDEO_RTSP_STREAM_MAIN]);

        uint32_t len0 = 0, len1 = 0;
        esp_err_t ret = dual_encoder_encode_pair(&s_encoder, s_camera.cap_buffer[slot],
                                                 s_sub_buf[slot], &len0, &len1);
        (void)camera_enqueue(&s_camera, slot);

        if (ret != ESP_OK) {
            continue;
        }
        const uint8_t *out0 = NULL, *out1 = NULL;
        uint32_t cap0 = 0, cap1 = 0;
        dual_encoder_get_output(&s_encoder, VIDEO_RTSP_STREAM_MAIN, &out0, &cap0);
        dual_encoder_get_output(&s_encoder, VIDEO_RTSP_STREAM_SUB, &out1, &cap1);
        if (len0 > 0) {
            rtsp_server_broadcast_h264(RTSP_STREAM_MAIN, out0, len0);
        }
        if (len1 > 0) {
            rtsp_server_broadcast_h264(RTSP_STREAM_SUB, out1, len1);
        }
    }
    s_enc_task = NULL;
    vTaskDelete(NULL);
}

/* ---- Pipeline lifecycle ------------------------------------------------- */

static void pipeline_start(void) {
    xSemaphoreTake(s_pipeline_mutex, portMAX_DELAY);
    if (s_pipeline_run || !s_scaler) {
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
    esp_err_t ret = camera_start(&s_camera, CONFIG_RTSP_CAMERA_WIDTH, CONFIG_RTSP_CAMERA_HEIGHT,
                                 V4L2_PIX_FMT_YUV420);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "camera_start failed: %s", esp_err_to_name(ret));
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

    s_pipeline_run = true;
    if (create_pinned(capture_task, "rtsp_cap", &s_cap_task, 1) != pdPASS ||
        create_pinned(ppa_task, "rtsp_ppa", &s_ppa_task, 1) != pdPASS ||
        create_pinned(encode_task, "rtsp_enc", &s_enc_task, 0) != pdPASS) {
        ESP_LOGE(TAG, "pipeline task create failed");
        s_pipeline_run = false;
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

    ESP_LOGI(TAG, "Dual-stream pipeline started (%dx%d + %dx%d @%ufps)", CONFIG_RTSP_CAMERA_WIDTH,
             CONFIG_RTSP_CAMERA_HEIGHT, CONFIG_RTSP_SUB_STREAM_WIDTH, CONFIG_RTSP_SUB_STREAM_HEIGHT,
             s_params[VIDEO_RTSP_STREAM_MAIN].fps);
    xSemaphoreGive(s_pipeline_mutex);
}

static void pipeline_stop(void) {
    xSemaphoreTake(s_pipeline_mutex, portMAX_DELAY);
    if (!s_pipeline_run) {
        xSemaphoreGive(s_pipeline_mutex);
        return;
    }
    s_pipeline_run = false;

    /* STREAMOFF unblocks VIDIOC_DQBUF in capture_task. */
    video_rtsp_camera_lock();
    (void)camera_stop(&s_camera);
    (void)camera_close(&s_camera);
    if (s_arbiter_resume) {
        (void)s_arbiter_resume(s_arbiter_ctx);
    }
    video_rtsp_camera_unlock();

    while (s_cap_task || s_ppa_task || s_enc_task) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    uint8_t slot = 0;
    while (xQueueReceive(s_ppa_q, &slot, 0) == pdTRUE) {
    }
    while (xQueueReceive(s_enc_q, &slot, 0) == pdTRUE) {
    }

    dual_encoder_close(&s_encoder);
    ESP_LOGI(TAG, "Dual-stream pipeline stopped");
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
    if (!s_pipeline_run) {
        xSemaphoreGive(s_params_mutex);
        return ESP_ERR_INVALID_STATE;
    }

    const video_rtsp_enc_params_t old = s_params[stream];
    const bool gop_changed = (in->gop != s_params[VIDEO_RTSP_STREAM_MAIN].gop);
    s_params[stream] = *in;
    if (gop_changed) {
        /* Dual hardware encoder shares one GOP across both streams. */
        s_params[VIDEO_RTSP_STREAM_MAIN].gop = in->gop;
        s_params[VIDEO_RTSP_STREAM_SUB].gop = in->gop;
        s_pending.gop[VIDEO_RTSP_STREAM_MAIN] = true;
        s_pending.gop[VIDEO_RTSP_STREAM_SUB] = true;
    }
    if (in->bitrate != old.bitrate) {
        s_pending.bitrate[stream] = true;
    }
    if (in->fps != old.fps) {
        s_pending.fps[stream] = true;
    }
    if (in->qp_min != old.qp_min || in->qp_max != old.qp_max) {
        s_reconfigure_pending = true;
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
    if (!s_params_mutex || !s_pipeline_run) {
        return ESP_ERR_INVALID_STATE;
    }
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
    memset(&s_pending, 0, sizeof(s_pending));
    s_reconfigure_pending = false;

    esp_err_t ret = camera_pipeline_init(i2c_bus);
    ESP_RETURN_ON_ERROR(ret, TAG, "camera_pipeline_init failed");

    ppa_scaler_config_t scaler_cfg = {
        .src_width = CONFIG_RTSP_CAMERA_WIDTH,
        .src_height = CONFIG_RTSP_CAMERA_HEIGHT,
        .dst_width = CONFIG_RTSP_SUB_STREAM_WIDTH,
        .dst_height = CONFIG_RTSP_SUB_STREAM_HEIGHT,
    };
    ret = ppa_scaler_init(&scaler_cfg, &s_scaler);
    ESP_RETURN_ON_ERROR(ret, TAG, "ppa_scaler_init failed");

    dual_encoder_config_t enc_cfg;
    build_encoder_config(&enc_cfg);
    ret = dual_encoder_init(&enc_cfg, &s_encoder);
    if (ret != ESP_OK) {
        ppa_scaler_deinit(s_scaler);
        s_scaler = NULL;
        return ret;
    }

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
    s_enc_q = xQueueCreate(PIPELINE_SLOTS, sizeof(uint8_t));
    if (!s_ppa_q || !s_enc_q) {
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
    if (s_ppa_q) {
        vQueueDelete(s_ppa_q);
        s_ppa_q = NULL;
    }
    if (s_enc_q) {
        vQueueDelete(s_enc_q);
        s_enc_q = NULL;
    }
    for (int i = 0; i < PIPELINE_SLOTS; i++) {
        if (s_sub_buf[i]) {
            esp_h264_free(s_sub_buf[i]);
            s_sub_buf[i] = NULL;
        }
    }
    dual_encoder_deinit(&s_encoder);
    ppa_scaler_deinit(s_scaler);
    s_scaler = NULL;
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

#define PERF_INTERVAL_MS 5000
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
    BaseType_t ret = xTaskCreate(perf_monitor_task, "rtsp_perf", PERF_TASK_STACK, NULL, 1, NULL);
    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create perf monitor task");
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "Performance monitor started (interval=%ds)", PERF_INTERVAL_MS / 1000);
    return ESP_OK;
}
