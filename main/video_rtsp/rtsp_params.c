/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "rtsp_params.h"
#include "esp_log.h"
#include "nvs.h"
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

static const char *TAG = "rtsp_params";
static const char *NVS_NAMESPACE = "rtsp_video";
/* Bump when compile-time encoder defaults (bitrate/GOP/QP) change so devices
 * with persisted parameters migrate cleanly instead of keeping old QP bounds. */
static const char *NVS_VERSION_KEY = "params_ver";
#define NVS_PARAMS_VERSION 4

static const char *const s_keys[VIDEO_RTSP_STREAM_COUNT][5] = {
    { "main_bitrate", "main_gop", "main_fps", "main_qp_min", "main_qp_max" },
#if CONFIG_RTSP_SUB_STREAM_ENABLE
    { "sub_bitrate",  "sub_gop",  "sub_fps",  "sub_qp_min",  "sub_qp_max"  },
#endif
};

static const uint32_t s_width[VIDEO_RTSP_STREAM_COUNT] = {
    CONFIG_RTSP_CAMERA_WIDTH,
#if CONFIG_RTSP_SUB_STREAM_ENABLE
    CONFIG_RTSP_SUB_STREAM_WIDTH,
#endif
};
static const uint32_t s_height[VIDEO_RTSP_STREAM_COUNT] = {
    CONFIG_RTSP_CAMERA_HEIGHT,
#if CONFIG_RTSP_SUB_STREAM_ENABLE
    CONFIG_RTSP_SUB_STREAM_HEIGHT,
#endif
};

void video_rtsp_params_defaults(video_rtsp_enc_params_t params[VIDEO_RTSP_STREAM_COUNT])
{
    params[VIDEO_RTSP_STREAM_MAIN] = (video_rtsp_enc_params_t) {
        .bitrate = CONFIG_RTSP_H264_BITRATE,
        .gop     = CONFIG_RTSP_H264_I_PERIOD,
        .fps     = 30,
        .qp_min  = CONFIG_RTSP_H264_MIN_QP,
        .qp_max  = CONFIG_RTSP_H264_MAX_QP,
    };
#if CONFIG_RTSP_SUB_STREAM_ENABLE
    params[VIDEO_RTSP_STREAM_SUB] = (video_rtsp_enc_params_t) {
        .bitrate = CONFIG_RTSP_SUB_STREAM_BITRATE,
        .gop     = CONFIG_RTSP_H264_I_PERIOD,
        .fps     = 30,
        .qp_min  = CONFIG_RTSP_SUB_STREAM_MIN_QP,
        .qp_max  = CONFIG_RTSP_SUB_STREAM_MAX_QP,
    };
#endif
}

bool video_rtsp_params_validate(const video_rtsp_enc_params_t *p)
{
    return p && p->bitrate >= VIDEO_RTSP_BITRATE_MIN &&
           p->bitrate <= VIDEO_RTSP_BITRATE_MAX &&
           p->gop >= VIDEO_RTSP_GOP_MIN && p->gop <= VIDEO_RTSP_GOP_MAX &&
           p->fps >= VIDEO_RTSP_FPS_MIN && p->fps <= VIDEO_RTSP_FPS_MAX &&
           p->qp_min <= VIDEO_RTSP_QP_MAX && p->qp_max <= VIDEO_RTSP_QP_MAX &&
           p->qp_min <= p->qp_max;
}

esp_err_t video_rtsp_params_load(video_rtsp_enc_params_t params[VIDEO_RTSP_STREAM_COUNT])
{
    video_rtsp_params_defaults(params);

    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return ESP_OK;  /* No persisted values yet */
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nvs_open(%s) failed: %s", NVS_NAMESPACE, esp_err_to_name(err));
        return err;
    }

    int32_t version = 0;
    if (nvs_get_i32(handle, NVS_VERSION_KEY, &version) != ESP_OK ||
        version != NVS_PARAMS_VERSION) {
        ESP_LOGI(TAG, "NVS params version %ld != %d, migrating to new defaults",
                 (long)version, NVS_PARAMS_VERSION);
        nvs_close(handle);
        return video_rtsp_params_save(params);
    }

    for (int i = 0; i < VIDEO_RTSP_STREAM_COUNT; i++) {
        video_rtsp_enc_params_t candidate = params[i];
        int32_t value = 0;
        if (nvs_get_i32(handle, s_keys[i][0], &value) == ESP_OK) {
            candidate.bitrate = (uint32_t)value;
        }
        if (nvs_get_i32(handle, s_keys[i][1], &value) == ESP_OK) {
            candidate.gop = (uint8_t)value;
        }
        if (nvs_get_i32(handle, s_keys[i][2], &value) == ESP_OK) {
            candidate.fps = (uint8_t)value;
        }
        if (nvs_get_i32(handle, s_keys[i][3], &value) == ESP_OK) {
            candidate.qp_min = (uint8_t)value;
        }
        if (nvs_get_i32(handle, s_keys[i][4], &value) == ESP_OK) {
            candidate.qp_max = (uint8_t)value;
        }
        if (video_rtsp_params_validate(&candidate)) {
            params[i] = candidate;
            ESP_LOGI(TAG, "stream%d loaded from NVS: %lubps gop=%u fps=%u qp=%u-%u",
                     i, (unsigned long)candidate.bitrate, candidate.gop, candidate.fps,
                     candidate.qp_min, candidate.qp_max);
        } else {
            ESP_LOGW(TAG, "stream%d NVS params invalid, using defaults", i);
        }
    }

    nvs_close(handle);
    return ESP_OK;
}

esp_err_t video_rtsp_params_save(const video_rtsp_enc_params_t params[VIDEO_RTSP_STREAM_COUNT])
{
    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_open(%s, RW) failed: %s", NVS_NAMESPACE, esp_err_to_name(err));
        return err;
    }

    for (int i = 0; i < VIDEO_RTSP_STREAM_COUNT; i++) {
        const int32_t values[5] = {
            (int32_t)params[i].bitrate,
            params[i].gop,
            params[i].fps,
            params[i].qp_min,
            params[i].qp_max,
        };
        for (int j = 0; j < 5; j++) {
            err = nvs_set_i32(handle, s_keys[i][j], values[j]);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "nvs_set_i32(%s) failed: %s", s_keys[i][j], esp_err_to_name(err));
                nvs_close(handle);
                return err;
            }
        }
    }

    err = nvs_set_i32(handle, NVS_VERSION_KEY, NVS_PARAMS_VERSION);
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

static bool parse_u32(const char *s, uint32_t *out)
{
    while (*s == ' ' || *s == '\t') {
        s++;
    }
    if (*s < '0' || *s > '9') {
        return false;
    }
    uint64_t v = 0;
    while (*s >= '0' && *s <= '9') {
        v = v * 10 + (uint32_t)(*s - '0');
        if (v > UINT32_MAX) {
            return false;
        }
        s++;
    }
    while (*s == ' ' || *s == '\t' || *s == '\r' || *s == '\n') {
        s++;
    }
    if (*s != '\0') {
        return false;
    }
    *out = (uint32_t)v;
    return true;
}

static bool match_field(const char *line, const char *name, const char **value)
{
    size_t len = strlen(name);
    if (strncasecmp(line, name, len) != 0) {
        return false;
    }
    const char *p = line + len;
    while (*p == ' ' || *p == '\t') {
        p++;
    }
    if (*p != ':') {
        return false;
    }
    *value = p + 1;
    return true;
}

rtsp_param_status_t rtsp_params_parse_line(const char *line, uint8_t stream_mask,
                                           video_rtsp_param_update_t *upd)
{
    if (!line || !upd) {
        return RTSP_PARAM_BAD_REQUEST;
    }
    while (*line == ' ' || *line == '\t') {
        line++;
    }
    if (strncasecmp(line, "x-h264-", 7) != 0) {
        return RTSP_PARAM_OK;  /* Other headers or blank keepalive lines */
    }

    const char *value = NULL;
    uint32_t num = 0;

    /* Static parameters are parsed for syntax but never applied at runtime. */
    if (match_field(line, "x-h264-width", &value) ||
        match_field(line, "x-h264-height", &value) ||
        match_field(line, "x-h264-qp-min", &value) ||
        match_field(line, "x-h264-qp-max", &value)) {
        if (!parse_u32(value, &num)) {
            return RTSP_PARAM_BAD_REQUEST;
        }
        return RTSP_PARAM_NOT_IMPLEMENTED;
    }

    if (match_field(line, "x-h264-force-idr", &value)) {
        if (!parse_u32(value, &num) || num > 1) {
            return RTSP_PARAM_BAD_REQUEST;
        }
        if (num == 1) {
            upd->force_idr = true;
        }
        return RTSP_PARAM_OK;
    }

    uint32_t field = 0;
    uint32_t min_val = 0, max_val = 0;
    if (match_field(line, "x-h264-bitrate", &value)) {
        field = VIDEO_RTSP_FIELD_BITRATE;
        min_val = VIDEO_RTSP_BITRATE_MIN;
        max_val = VIDEO_RTSP_BITRATE_MAX;
    } else if (match_field(line, "x-h264-gop", &value)) {
        field = VIDEO_RTSP_FIELD_GOP;
        min_val = VIDEO_RTSP_GOP_MIN;
        max_val = VIDEO_RTSP_GOP_MAX;
    } else if (match_field(line, "x-h264-fps", &value)) {
        field = VIDEO_RTSP_FIELD_FPS;
        min_val = VIDEO_RTSP_FPS_MIN;
        max_val = VIDEO_RTSP_FPS_MAX;
    } else {
        return RTSP_PARAM_BAD_REQUEST;  /* Unknown x-h264-* field */
    }

    if (!parse_u32(value, &num) || num < min_val || num > max_val) {
        return RTSP_PARAM_BAD_REQUEST;
    }

    /* GOP is shared by the dual hardware encoder; always update both streams. */
    uint8_t mask = (field == VIDEO_RTSP_FIELD_GOP)
                       ? (uint8_t)((1U << VIDEO_RTSP_STREAM_COUNT) - 1U)
                       : stream_mask;
    for (int i = 0; i < VIDEO_RTSP_STREAM_COUNT; i++) {
        if ((mask & (1U << i)) == 0) {
            continue;
        }
        switch (field) {
        case VIDEO_RTSP_FIELD_BITRATE:
            upd->stream[i].bitrate = num;
            break;
        case VIDEO_RTSP_FIELD_GOP:
            upd->stream[i].gop = (uint8_t)num;
            break;
        case VIDEO_RTSP_FIELD_FPS:
            upd->stream[i].fps = (uint8_t)num;
            break;
        default:
            break;
        }
        upd->mask[i] |= field;
    }
    return RTSP_PARAM_OK;
}

int rtsp_params_format(const video_rtsp_enc_params_t *p, uint8_t stream, char *buf, size_t len)
{
    if (!p || stream >= VIDEO_RTSP_STREAM_COUNT || !buf || len == 0) {
        return -1;
    }
    return snprintf(buf, len,
                    "x-h264-bitrate: %lu\r\n"
                    "x-h264-gop: %u\r\n"
                    "x-h264-fps: %u\r\n"
                    "x-h264-qp-min: %u\r\n"
                    "x-h264-qp-max: %u\r\n"
                    "x-h264-width: %lu\r\n"
                    "x-h264-height: %lu\r\n",
                    (unsigned long)p->bitrate, p->gop, p->fps,
                    p->qp_min, p->qp_max,
                    (unsigned long)s_width[stream], (unsigned long)s_height[stream]);
}
