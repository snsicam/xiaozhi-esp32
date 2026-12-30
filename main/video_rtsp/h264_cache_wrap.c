/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Patch wrappers around the per-frame cache maintenance calls made by
 * esp_h264_enc_process() (linker --wrap, see main/CMakeLists.txt):
 *
 *  - esp_h264_cache_check_and_writeback(): the input frame is written by the
 *    ISP DMA and the CPU never dirties it (video_rtsp invalidates each slot
 *    once before first use), so the 3.1MB C2M writeback per frame is pure
 *    overhead. Full-frame ranges (>= 2MB) are skipped.
 *
 *  - esp_h264_cache_check_and_writeback_invalidate(): called on the whole
 *    bitstream buffer (1MB) before DMA. The only CPU-written bytes are the
 *    SPS/PPS/slice header at the very start of the buffer, so only the first
 *    4KB is synced instead of the full 1MB.
 *
 * The remaining real cache operations are timed so enc stats can report how
 * much of the encode window they consume.
 */

#include <stdint.h>
#include "esp_timer.h"

void __real_esp_h264_cache_check_and_writeback(uint8_t *addr, uint32_t length);
void __real_esp_h264_cache_check_and_writeback_invalidate(uint8_t *addr, uint32_t length);
void __real_esp_h264_cache_check_and_invalidate(uint8_t *addr, uint32_t length);

#define FULL_FRAME_THRESHOLD (2U * 1024U * 1024U)
#define BITSTREAM_BUF_THRESHOLD (512U * 1024U)
#define BITSTREAM_HEADER_SYNC 4096U

static uint32_t s_cache_us;
static uint32_t s_cache_calls;

uint32_t h264_cache_wrap_take_us(uint32_t *calls)
{
    uint32_t us = s_cache_us;
    s_cache_us = 0;
    if (calls) {
        *calls = s_cache_calls;
    }
    s_cache_calls = 0;
    return us;
}

static void timed_writeback(uint8_t *addr, uint32_t length)
{
    int64_t t0 = esp_timer_get_time();
    __real_esp_h264_cache_check_and_writeback(addr, length);
    s_cache_us += (uint32_t)(esp_timer_get_time() - t0);
    s_cache_calls++;
}

void __wrap_esp_h264_cache_check_and_writeback(uint8_t *addr, uint32_t length)
{
    if (length >= FULL_FRAME_THRESHOLD) {
        return;
    }
    timed_writeback(addr, length);
}

void __wrap_esp_h264_cache_check_and_writeback_invalidate(uint8_t *addr, uint32_t length)
{
    if (length >= BITSTREAM_BUF_THRESHOLD) {
        length = BITSTREAM_HEADER_SYNC;
    }
    int64_t t0 = esp_timer_get_time();
    __real_esp_h264_cache_check_and_writeback_invalidate(addr, length);
    s_cache_us += (uint32_t)(esp_timer_get_time() - t0);
    s_cache_calls++;
}

void __wrap_esp_h264_cache_check_and_invalidate(uint8_t *addr, uint32_t length)
{
    int64_t t0 = esp_timer_get_time();
    __real_esp_h264_cache_check_and_invalidate(addr, length);
    s_cache_us += (uint32_t)(esp_timer_get_time() - t0);
    s_cache_calls++;
}
