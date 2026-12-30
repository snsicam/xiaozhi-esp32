/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/time.h>
#include "esp_log.h"
#include "esp_check.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "linux/videodev2.h"
#include "esp_video_isp_ioctl.h"
#include "esp_video_ioctl.h"
#include "esp_video_device.h"
#include "driver/i2c_master.h"

#if CONFIG_CAMERA_OV5647
#define OV5647_SCCB_ADDR          0x36
#define OV5647_REG_ISP_CTRL01     0x5001
#define OV5647_REG_ISP_CTRL02     0x5002
#define OV5647_REG_AGC_CEILING_H  0x3a18
#define OV5647_REG_AGC_CEILING_L  0x3a19
/* Q6.4 gain format: 0x0080 = 8x. The RAW10 OV5647 init tables (1920x1080 and
 * 1280x960 binning) set 0x03ff (~64x), which makes the sensor's internal AGC
 * crank gain in indoor light and produces heavy noise. Lower this value for
 * less noise (darker max brightness). */
#define OV5647_AGC_CEILING        0x00c0
#endif
#include "camera_pipeline.h"

static const char *TAG = "cam_pipe";

static int s_isp_fd = -1;  /* Cached ISP device fd for persistent control settings */
#if CONFIG_CAMERA_OV5647
static i2c_master_dev_handle_t s_sensor_dev;

static esp_err_t ov5647_write_reg(uint16_t reg, uint8_t val)
{
    uint8_t buf[3] = { (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF), val };
    return i2c_master_transmit(s_sensor_dev, buf, sizeof(buf), 100);
}
#endif

esp_err_t camera_pipeline_init(i2c_master_bus_handle_t i2c_bus)
{
#if CONFIG_CAMERA_OV5647
    if (s_sensor_dev != NULL) {
        return ESP_OK;
    }

    i2c_device_config_t sensor_dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = OV5647_SCCB_ADDR,
        .scl_speed_hz = 100000,
    };
    return i2c_master_bus_add_device(i2c_bus, &sensor_dev_cfg, &s_sensor_dev);
#else
    /* Sensor AWB/AGC is handled by the sensor driver and IPA; no direct
     * SCCB register overrides are needed (e.g. SC2336 at 0x30). */
    (void)i2c_bus;
    return ESP_OK;
#endif
}

esp_err_t camera_open(camera_ctx_t *ctx)
{
    struct v4l2_capability cap;

    memset(ctx, 0, sizeof(*ctx));
    ctx->cap_fd = open(ESP_VIDEO_MIPI_CSI_DEVICE_NAME, O_RDONLY);
    ESP_RETURN_ON_FALSE(ctx->cap_fd >= 0, ESP_FAIL, TAG, "Failed to open %s", ESP_VIDEO_MIPI_CSI_DEVICE_NAME);

    ESP_RETURN_ON_FALSE(ioctl(ctx->cap_fd, VIDIOC_QUERYCAP, &cap) == 0,
                        ESP_FAIL, TAG, "QUERYCAP failed");

    ESP_LOGI(TAG, "Camera: %s (%s)", cap.card, cap.driver);
    ESP_LOGI(TAG, "  Capabilities: 0x%08lx", (unsigned long)cap.capabilities);

    /* Enumerate available formats */
    struct v4l2_fmtdesc fmtdesc = {
        .type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
    };
    ESP_LOGI(TAG, "  Available formats:");
    while (ioctl(ctx->cap_fd, VIDIOC_ENUM_FMT, &fmtdesc) == 0) {
        ESP_LOGI(TAG, "    [%lu] %s (0x%08lx)", (unsigned long)fmtdesc.index,
                 fmtdesc.description, (unsigned long)fmtdesc.pixelformat);
        fmtdesc.index++;
    }

    return ESP_OK;
}

/*
 * ISP color profiles derived from Raspberry Pi libcamera OV5647 tuning.
 * Each profile has a CCM tuned for a specific color temperature range
 * and matching white balance gains.
 *
 * Source: https://github.com/raspberrypi/libcamera ov5647.json
 */
typedef struct {
    const char *name;
    float ccm[3][3];
    float wb_red_gain;
    float wb_blue_gain;
} isp_color_profile_t;

static const isp_color_profile_t s_profiles[] = {
    [0] = {  /* 2873K: Incandescent / Tungsten */
        .name = "Tungsten",
        .ccm = {
            {  1.88195f, -0.26249f, -0.61946f },
            { -0.40081f,  1.77632f, -0.37551f },
            {  0.00257f, -0.75415f,  1.75158f },
        },
        .wb_red_gain  = 1.50f,
        .wb_blue_gain = 1.76f,
    },
    [1] = {  /* 3725K: Warm Indoor */
        .name = "Indoor-Warm",
        .ccm = {
            {  1.94343f, -0.50885f, -0.43458f },
            { -0.38988f,  1.85523f, -0.46535f },
            { -0.00887f, -0.74623f,  1.75510f },
        },
        .wb_red_gain  = 1.46f,
        .wb_blue_gain = 1.49f,
    },
    [2] = {  /* 5095K: Fluorescent / Office */
        .name = "Fluorescent",
        .ccm = {
            {  2.00666f, -0.63316f, -0.37350f },
            { -0.40071f,  1.94742f, -0.54671f },
            { -0.03109f, -0.83048f,  1.86157f },
        },
        .wb_red_gain  = 1.37f,
        .wb_blue_gain = 1.33f,
    },
    [3] = {  /* 6015K: Daylight / Outdoor */
        .name = "Daylight",
        .ccm = {
            {  1.99726f, -0.63965f, -0.35761f },
            { -0.40616f,  1.94421f, -0.53805f },
            { -0.01886f, -0.73970f,  1.75855f },
        },
        .wb_red_gain  = 1.30f,
        .wb_blue_gain = 1.24f,
    },
    [4] = {  /* 6865K: Cloudy / Overcast */
        .name = "Cloudy",
        .ccm = {
            {  2.05107f, -0.68023f, -0.37084f },
            { -0.42693f,  1.93461f, -0.50768f },
            { -0.01654f, -0.69652f,  1.71306f },
        },
        .wb_red_gain  = 1.26f,
        .wb_blue_gain = 1.21f,
    },
    [5] = {  /* 7600K: Cool Daylight / Shade */
        .name = "Shade",
        .ccm = {
            {  2.06599f, -0.39161f, -0.67439f },
            { -0.43251f,  1.92138f, -0.48887f },
            { -0.01948f, -0.77319f,  1.79267f },
        },
        .wb_red_gain  = 1.22f,
        .wb_blue_gain = 1.19f,
    },
};

_Static_assert(sizeof(s_profiles) / sizeof(s_profiles[0]) == ISP_NUM_PROFILES,
               "s_profiles array size must match ISP_NUM_PROFILES");
#ifdef CONFIG_ISP_DEFAULT_PROFILE_INDEX
#define ISP_DEFAULT_PROFILE CONFIG_ISP_DEFAULT_PROFILE_INDEX
#else
#define ISP_DEFAULT_PROFILE 3  /* Daylight */
#endif

void camera_apply_isp_profile(int profile_idx)
{
    if (profile_idx < 0 || profile_idx >= ISP_NUM_PROFILES) {
        profile_idx = ISP_DEFAULT_PROFILE;
    }
    const isp_color_profile_t *p = &s_profiles[profile_idx];

    /* ISP controls go to the ISP device, not the CSI capture device.
     * The fd is cached because the ISP driver resets controls when the
     * fd is closed — so we keep it open for the lifetime of the process. */
    if (s_isp_fd < 0) {
        s_isp_fd = open(ESP_VIDEO_ISP1_DEVICE_NAME, O_RDWR);
        if (s_isp_fd < 0) {
            ESP_LOGW(TAG, "Cannot open ISP device %s, skipping color config",
                     ESP_VIDEO_ISP1_DEVICE_NAME);
            return;
        }
    }
    int fd = s_isp_fd;

    ESP_LOGI(TAG, "Applying ISP profile [%d] '%s' via %s",
             profile_idx, p->name, ESP_VIDEO_ISP1_DEVICE_NAME);

    /* Color Correction Matrix */
    esp_video_isp_ccm_t ccm = { .enable = true };
    memcpy(ccm.matrix, p->ccm, sizeof(p->ccm));

    struct v4l2_ext_control ccm_ctrl = {
        .id = V4L2_CID_USER_ESP_ISP_CCM, .size = sizeof(ccm), .ptr = &ccm,
    };
    struct v4l2_ext_controls ctrls = { .count = 1, .controls = &ccm_ctrl };
    if (ioctl(fd, VIDIOC_S_EXT_CTRLS, &ctrls) == 0) {
        ESP_LOGI(TAG, "  CCM applied");
    } else {
        ESP_LOGW(TAG, "  CCM set failed");
    }

    /* White Balance gains */
    esp_video_isp_wb_t wb = {
        .enable = true, .red_gain = p->wb_red_gain, .blue_gain = p->wb_blue_gain,
    };

    struct v4l2_ext_control wb_ctrl = {
        .id = V4L2_CID_USER_ESP_ISP_WB, .size = sizeof(wb), .ptr = &wb,
    };
    ctrls.controls = &wb_ctrl;
    if (ioctl(fd, VIDIOC_S_EXT_CTRLS, &ctrls) == 0) {
        ESP_LOGI(TAG, "  WB applied (R=%.2f B=%.2f)", wb.red_gain, wb.blue_gain);
    } else {
        ESP_LOGW(TAG, "  WB set failed");
    }

    /* Gamma Correction: sRGB-like curve (gamma ~2.2)
     * x values must match esp_isp_gamma_fill_curve_points() pattern:
     * - pt[0].x must be > 0 (x_prev starts at 0, validation: x_i > x_prev)
     * - each x delta must be a power of 2 (delta & (delta-1) == 0)
     * - pt[15].x must be exactly 255 (validated, then treated as 256 internally)
     * Valid sequence: 16, 32, 48, ..., 240, 255 (deltas: all 16, last treated as 16) */
    esp_video_isp_gamma_t gamma = {
        .enable = true,
        .points = {
            { .x =  16, .y =  72 },
            { .x =  32, .y =  99 },
            { .x =  48, .y = 119 },
            { .x =  64, .y = 136 },
            { .x =  80, .y = 151 },
            { .x =  96, .y = 164 },
            { .x = 112, .y = 175 },
            { .x = 128, .y = 186 },
            { .x = 144, .y = 197 },
            { .x = 160, .y = 206 },
            { .x = 176, .y = 215 },
            { .x = 192, .y = 224 },
            { .x = 208, .y = 232 },
            { .x = 224, .y = 240 },
            { .x = 240, .y = 248 },
            { .x = 255, .y = 255 },
        },
    };

    struct v4l2_ext_control gamma_ctrl = {
        .id = V4L2_CID_USER_ESP_ISP_GAMMA, .size = sizeof(gamma), .ptr = &gamma,
    };
    ctrls.controls = &gamma_ctrl;
    if (ioctl(fd, VIDIOC_S_EXT_CTRLS, &ctrls) == 0) {
        ESP_LOGI(TAG, "  Gamma applied (sRGB ~2.2)");
    } else {
        ESP_LOGW(TAG, "  Gamma set failed");
    }

    /* Sharpening: moderate edge enhancement */
    esp_video_isp_sharpen_t sharpen = {
        .enable = true,
        .h_thresh = 40,
        .l_thresh = 10,
        .h_coeff = 1.5f,
        .m_coeff = 0.5f,
        .matrix = {
            { 1, 2, 1 },
            { 2, 4, 2 },
            { 1, 2, 1 },
        },
    };

    struct v4l2_ext_control sharpen_ctrl = {
        .id = V4L2_CID_USER_ESP_ISP_SHARPEN, .size = sizeof(sharpen), .ptr = &sharpen,
    };
    ctrls.controls = &sharpen_ctrl;
    if (ioctl(fd, VIDIOC_S_EXT_CTRLS, &ctrls) == 0) {
        ESP_LOGI(TAG, "  Sharpen applied (moderate)");
    } else {
        ESP_LOGW(TAG, "  Sharpen set failed");
    }

    /* BF (Bayer Filter) Denoising: reduces sensor noise in raw Bayer domain.
     * Level range [2, 20]; higher = more smoothing but also more detail loss.
     * Matrix is a 3x3 Gaussian-like kernel for spatial weighting. */
    esp_video_isp_bf_t bf = {
        .enable = true,
        .level = 8,
        .matrix = {
            { 1, 2, 1 },
            { 2, 4, 2 },
            { 1, 2, 1 },
        },
    };

    struct v4l2_ext_control bf_ctrl = {
        .id = V4L2_CID_USER_ESP_ISP_BF, .size = sizeof(bf), .ptr = &bf,
    };
    ctrls.controls = &bf_ctrl;
    if (ioctl(fd, VIDIOC_S_EXT_CTRLS, &ctrls) == 0) {
        ESP_LOGI(TAG, "  BF denoise applied (level=%d)", bf.level);
    } else {
        ESP_LOGW(TAG, "  BF denoise set failed");
    }

    /* Demosaic: converts raw Bayer pattern to full RGB.
     * gradient_ratio controls edge sensitivity — higher values preserve
     * edges better but may introduce artifacts at very high settings. */
    esp_video_isp_demosaic_t demosaic = {
        .enable = true,
        .gradient_ratio = 1.0f,
    };

    struct v4l2_ext_control demosaic_ctrl = {
        .id = V4L2_CID_USER_ESP_ISP_DEMOSAIC, .size = sizeof(demosaic), .ptr = &demosaic,
    };
    ctrls.controls = &demosaic_ctrl;
    if (ioctl(fd, VIDIOC_S_EXT_CTRLS, &ctrls) == 0) {
        ESP_LOGI(TAG, "  Demosaic applied (grad_ratio=%.1f)", demosaic.gradient_ratio);
    } else {
        ESP_LOGW(TAG, "  Demosaic set failed");
    }

    /*
     * BLC (Black Level Correction) is handled by the sensor IPA JSON
     * ("acc.blc") and applied by the ISP pipeline controller.
     */
}

esp_err_t camera_start(camera_ctx_t *ctx, uint32_t width, uint32_t height, uint32_t pixfmt)
{
    struct v4l2_format fmt = {
        .type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
        .fmt.pix = {
            .width       = width,
            .height      = height,
            .pixelformat = pixfmt,
        },
    };

    ESP_LOGI(TAG, "Setting format %lux%lu pixfmt=0x%08lx",
             (unsigned long)width, (unsigned long)height, (unsigned long)pixfmt);
    ESP_RETURN_ON_FALSE(ioctl(ctx->cap_fd, VIDIOC_S_FMT, &fmt) == 0,
                        ESP_FAIL, TAG, "S_FMT failed");

    ctx->width = fmt.fmt.pix.width;
    ctx->height = fmt.fmt.pix.height;
    ctx->pixel_format = fmt.fmt.pix.pixelformat;
    ESP_LOGI(TAG, "Negotiated: %lux%lu", (unsigned long)ctx->width, (unsigned long)ctx->height);

    /* Request buffers */
    struct v4l2_requestbuffers req = {
        .count  = CAM_BUFFER_COUNT,
        .type   = V4L2_BUF_TYPE_VIDEO_CAPTURE,
        .memory = V4L2_MEMORY_MMAP,
    };
    ESP_RETURN_ON_FALSE(ioctl(ctx->cap_fd, VIDIOC_REQBUFS, &req) == 0,
                        ESP_FAIL, TAG, "REQBUFS failed");

    /* Map and queue buffers */
    for (int i = 0; i < CAM_BUFFER_COUNT; i++) {
        struct v4l2_buffer buf = {
            .type   = V4L2_BUF_TYPE_VIDEO_CAPTURE,
            .memory = V4L2_MEMORY_MMAP,
            .index  = i,
        };
        ESP_RETURN_ON_FALSE(ioctl(ctx->cap_fd, VIDIOC_QUERYBUF, &buf) == 0,
                            ESP_FAIL, TAG, "QUERYBUF %d failed", i);

        ctx->cap_buffer[i] = mmap(NULL, buf.length, PROT_READ | PROT_WRITE,
                                  MAP_SHARED, ctx->cap_fd, buf.m.offset);
        ESP_RETURN_ON_FALSE(ctx->cap_buffer[i] != MAP_FAILED,
                            ESP_FAIL, TAG, "mmap %d failed", i);
        ctx->cap_buf_size[i] = buf.length;

        ESP_RETURN_ON_FALSE(ioctl(ctx->cap_fd, VIDIOC_QBUF, &buf) == 0,
                            ESP_FAIL, TAG, "QBUF %d failed", i);
    }

    /* Bound VIDIOC_DQBUF: esp_video's default is portMAX_DELAY and STREAMOFF
     * does not wake a blocked dequeue, so a capture task could block forever
     * and pipeline_stop() would hang holding the pipeline mutex. */
    struct timeval dq_tv = { .tv_sec = 0, .tv_usec = 100 * 1000 };
    if (ioctl(ctx->cap_fd, VIDIOC_S_DQBUF_TIMEOUT, &dq_tv) != 0) {
        ESP_LOGW(TAG, "Failed to set DQBUF timeout");
    }

    /* Start streaming */
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    ESP_RETURN_ON_FALSE(ioctl(ctx->cap_fd, VIDIOC_STREAMON, &type) == 0,
                        ESP_FAIL, TAG, "STREAMON failed");

    ESP_LOGI(TAG, "Camera streaming started (%lu buffers)", (unsigned long)CAM_BUFFER_COUNT);

#if CONFIG_CAMERA_OV5647
    /*
     * Keep the OV5647 internal AWB enabled (0x5001 bit0 = awb_en,
     * 0x5002 bit0 = awb_gain_en, both reset to 1). The ISP WBG/AWB path
     * requires ESP32-P4 rev v3.0+; on older silicon it returns
     * ESP_ERR_NOT_SUPPORTED, so disabling the sensor AWB leaves the image
     * with no white balance at all and produces a strong green cast.
     */
    esp_err_t ret = ov5647_write_reg(OV5647_REG_ISP_CTRL02, 0x41);
    if (ret == ESP_OK) {
        ret = ov5647_write_reg(OV5647_REG_ISP_CTRL01, 0x01);
    }
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "OV5647 internal AWB enabled");
    } else {
        ESP_LOGW(TAG, "OV5647 AWB enable write failed: %s", esp_err_to_name(ret));
    }

    /* Override the sensor init table's AGC ceiling to reduce low-light noise */
    ret = ov5647_write_reg(OV5647_REG_AGC_CEILING_H, (OV5647_AGC_CEILING >> 8) & 0xFF);
    if (ret == ESP_OK) {
        ret = ov5647_write_reg(OV5647_REG_AGC_CEILING_L, OV5647_AGC_CEILING & 0xFF);
    }
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "OV5647 AGC ceiling set to 0x%04x (%.1fx)",
                 OV5647_AGC_CEILING, OV5647_AGC_CEILING / 16.0f);
    } else {
        ESP_LOGW(TAG, "OV5647 AGC ceiling write failed: %s", esp_err_to_name(ret));
    }
#endif

    /*
     * ISP color pipeline (AWB, AGC, ACC/CCM, AEN gamma/sharpen, ADN BF, BLC)
     * is driven automatically by IPA once streaming starts. Do not apply a
     * fixed profile here, otherwise white balance would be locked to a single
     * color temperature. Manual profiles remain available via camera_apply_isp_profile().
     */

    return ESP_OK;
}

esp_err_t camera_streamoff(camera_ctx_t *ctx)
{
    if (!ctx || ctx->cap_fd < 0) {
        return ESP_FAIL;
    }
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    return ioctl(ctx->cap_fd, VIDIOC_STREAMOFF, &type) == 0 ? ESP_OK : ESP_FAIL;
}

esp_err_t camera_stop(camera_ctx_t *ctx)
{
    if (!ctx) {
        return ESP_FAIL;
    }
    if (ctx->cap_fd >= 0) {
        (void)camera_streamoff(ctx);
    }

    for (int i = 0; i < CAM_BUFFER_COUNT; i++) {
        if (ctx->cap_buffer[i] && ctx->cap_buffer[i] != MAP_FAILED) {
            munmap(ctx->cap_buffer[i], ctx->cap_buf_size[i]);
            ctx->cap_buffer[i] = NULL;
        }
    }

    ESP_LOGI(TAG, "Camera streaming stopped");
    return ESP_OK;
}

void camera_close(camera_ctx_t *ctx)
{
    if (ctx->cap_fd >= 0) {
        close(ctx->cap_fd);
        ctx->cap_fd = -1;
    }
}

esp_err_t camera_dequeue(camera_ctx_t *ctx, uint32_t *buf_index, uint32_t *bytesused)
{
    struct v4l2_buffer buf = {
        .type   = V4L2_BUF_TYPE_VIDEO_CAPTURE,
        .memory = V4L2_MEMORY_MMAP,
    };

    /* Timeout is expected while stopping; do not log it as an error. */
    if (ioctl(ctx->cap_fd, VIDIOC_DQBUF, &buf) != 0) {
        return ESP_FAIL;
    }

    *buf_index = buf.index;
    *bytesused = buf.bytesused;
    return ESP_OK;
}

esp_err_t camera_enqueue(camera_ctx_t *ctx, uint32_t buf_index)
{
    struct v4l2_buffer buf = {
        .type   = V4L2_BUF_TYPE_VIDEO_CAPTURE,
        .memory = V4L2_MEMORY_MMAP,
        .index  = buf_index,
    };

    ESP_RETURN_ON_FALSE(ioctl(ctx->cap_fd, VIDIOC_QBUF, &buf) == 0,
                        ESP_FAIL, TAG, "QBUF failed");
    return ESP_OK;
}
