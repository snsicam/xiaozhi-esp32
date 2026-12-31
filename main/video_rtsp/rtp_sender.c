/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * RTP H.264 packetization per RFC 6184.
 *
 * Supports:
 *   - Single NAL Unit packets (NAL size <= MTU)
 *   - FU-A fragmentation (NAL size > MTU)
 *
 * Timestamp clock: 90kHz (standard for H.264 RTP).
 */

#include "rtp_sender.h"
#include <errno.h>
#include <string.h>
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char* TAG = "rtp";

/* Diagnostic counter: datagrams that exhausted all sendto() retries. */
static volatile uint32_t s_send_fail_count;

uint32_t rtp_send_fail_count(void) { return s_send_fail_count; }

/* Ethernet MTU=1500, IP=20, UDP=8, RTP=12 → max payload ~1400 */
#define RTP_MTU 1400
#define RTP_HEADER_SIZE 12

/* On sendto() failure retry with short backoff. Two different kinds of
 * failures are hidden here:
 *  - ESP-Hosted flow-control backpressure (lwIP sendto returns ENOBUFS while
 *    the C5 SDIO RX queue is above its high-water mark). At 8Mbps the C5 can
 *    stay throttled for 20-50ms while its recv task waits for WiFi TX buffers
 *    to free up; aborting after 20 retries turned a transient pause into a
 *    truncated frame + wait-for-IDR (about 1s of dropped frames), so allow up
 *    to ~100ms before giving up.
 *  - socket errors. */
#define RTP_SEND_RETRIES 100
#define RTP_SEND_RETRY_DELAY_MS 1

/* WiFi-only intra-frame pacing: the C5 SDIO RX queue holds 40 x 1536B and
 * asserts flow control at 80% (32 packets). At 2 packets/tick that high-water
 * mark fills in ~16ms, so even a brief C5 WiFi TX stall triggers
 * HOST_INT_START_THROTTLE, making the host drop packets (flowctrl_drop) and
 * stalling rtx_task until the queue flush. 1 packet/tick (~1.4MB/s = ~11Mbps)
 * still covers the 7-8Mbps video stream while doubling the time to reach the
 * throttle threshold (~32ms). Ethernet has no such bottleneck, so pacing is
 * enabled per session only when the client is on the WiFi interface. */
#define RTP_PACE_PKTS_PER_TICK 1

/* 90kHz clock ticks per frame at 30fps */
#define TICKS_PER_FRAME_30FPS 3000

/*
 * Send one RTP datagram, retrying on transient sendto() errors.
 * Returns sent length on success, -1 if all retries failed.
 */
static int rtp_send_datagram(rtp_session_t* s, const uint8_t* pkt, size_t len) {
    int ret = -1;

    for (int attempt = 0; attempt < RTP_SEND_RETRIES; attempt++) {
        ret = sendto(s->sock_fd, pkt, len, 0, (struct sockaddr*)&s->dest, sizeof(s->dest));
        if (ret == (int)len) {
            if (s->pace_tx && ++s->pace_cnt >= RTP_PACE_PKTS_PER_TICK) {
                s->pace_cnt = 0;
                vTaskDelay(1);
            }
            return ret;
        }
        if (ret >= 0) {
            ESP_LOGW(TAG, "sendto short write: %d/%u", ret, (unsigned)len);
        }
        vTaskDelay(pdMS_TO_TICKS(RTP_SEND_RETRY_DELAY_MS));
    }

    s_send_fail_count++;
    ESP_LOGW(TAG, "sendto failed after %d retries: errno %d (len=%u)", RTP_SEND_RETRIES, errno,
             (unsigned)len);
    return -1;
}

/*
 * Build an RTP header (12 bytes) into buf.
 * V=2, P=0, X=0, CC=0, M=marker, PT=96
 */
static void rtp_build_header(uint8_t* buf, rtp_session_t* s, bool marker) {
    buf[0] = 0x80;                        /* V=2 */
    buf[1] = (marker ? 0x80 : 0x00) | 96; /* M + PT=96 */
    buf[2] = (s->seq >> 8) & 0xFF;
    buf[3] = s->seq & 0xFF;
    buf[4] = (s->timestamp >> 24) & 0xFF;
    buf[5] = (s->timestamp >> 16) & 0xFF;
    buf[6] = (s->timestamp >> 8) & 0xFF;
    buf[7] = s->timestamp & 0xFF;
    buf[8] = (s->ssrc >> 24) & 0xFF;
    buf[9] = (s->ssrc >> 16) & 0xFF;
    buf[10] = (s->ssrc >> 8) & 0xFF;
    buf[11] = s->ssrc & 0xFF;
}

/*
 * Find the next NAL unit in an Annex-B stream.
 * Looks for 00 00 00 01 or 00 00 01 start codes.
 * Returns pointer to first byte after start code, sets *nal_len.
 */
static const uint8_t* find_next_nal(const uint8_t* data, size_t len, size_t* nal_len) {
    const uint8_t* p = data;
    const uint8_t* end = data + len;

    /* Skip to start code */
    while (p + 3 < end) {
        if (p[0] == 0 && p[1] == 0 && p[2] == 1) {
            p += 3;
            goto found;
        }
        if (p[0] == 0 && p[1] == 0 && p[2] == 0 && p + 3 < end && p[3] == 1) {
            p += 4;
            goto found;
        }
        p++;
    }
    return NULL;

found:;
    /* Find end of this NAL (next start code or end of data) */
    const uint8_t* nal_start = p;
    const uint8_t* q = p;
    while (q + 2 < end) {
        if (q[0] == 0 && q[1] == 0 && (q[2] == 1 || (q[2] == 0 && q + 3 < end && q[3] == 1))) {
            break;
        }
        q++;
    }
    if (q + 2 >= end) {
        q = end;
    }
    /* Trim trailing zeros before next start code */
    while (q > nal_start && q[-1] == 0) {
        q--;
    }
    *nal_len = q - nal_start;
    return nal_start;
}

/*
 * Send a single NAL unit that fits in one RTP packet.
 * RTP payload = NAL header + NAL body (the NAL byte is part of the data).
 */
static esp_err_t send_single_nal(rtp_session_t* s, const uint8_t* nal, size_t nal_len,
                                 bool last_nal) {
    uint8_t pkt[RTP_HEADER_SIZE + RTP_MTU];
    rtp_build_header(pkt, s, last_nal);

    memcpy(pkt + RTP_HEADER_SIZE, nal, nal_len);

    bool ok = (rtp_send_datagram(s, pkt, RTP_HEADER_SIZE + nal_len) >= 0);
    s->seq++;
    return ok ? ESP_OK : ESP_FAIL;
}

/*
 * Send a large NAL unit using FU-A fragmentation (RFC 6184 Section 5.8).
 *
 * FU-A packet format:
 *   [RTP Header (12)] [FU Indicator (1)] [FU Header (1)] [FU Payload (N)]
 *
 * FU Indicator: (nal[0] & 0xE0) | 28  (type=28 for FU-A)
 * FU Header:    S|E|R|Type  (S=start, E=end, R=0, Type=nal[0]&0x1F)
 */
static esp_err_t send_fua_nal(rtp_session_t* s, const uint8_t* nal, size_t nal_len, bool last_nal) {
    uint8_t pkt[RTP_HEADER_SIZE + 2 + RTP_MTU];
    uint8_t fu_indicator = (nal[0] & 0xE0) | 28; /* NRI + FU-A type */
    uint8_t nal_type = nal[0] & 0x1F;

    /* Skip the first NAL header byte — it's encoded in FU indicator/header */
    const uint8_t* payload = nal + 1;
    size_t remaining = nal_len - 1;
    size_t max_frag = RTP_MTU - 2; /* 2 bytes for FU indicator + FU header */
    bool first = true;

    while (remaining > 0) {
        size_t frag_len = (remaining > max_frag) ? max_frag : remaining;
        bool last_frag = (frag_len == remaining);

        /* Marker bit set on last fragment of last NAL in frame */
        rtp_build_header(pkt, s, last_nal && last_frag);

        /* FU Indicator */
        pkt[RTP_HEADER_SIZE] = fu_indicator;

        /* FU Header: S=start, E=end, R=0, Type */
        uint8_t fu_header = nal_type;
        if (first)
            fu_header |= 0x80; /* S bit */
        if (last_frag)
            fu_header |= 0x40; /* E bit */
        pkt[RTP_HEADER_SIZE + 1] = fu_header;

        memcpy(pkt + RTP_HEADER_SIZE + 2, payload, frag_len);

        bool ok = (rtp_send_datagram(s, pkt, RTP_HEADER_SIZE + 2 + frag_len) >= 0);
        s->seq++;
        if (!ok) {
            return ESP_FAIL;
        }

        payload += frag_len;
        remaining -= frag_len;
        first = false;
    }

    return ESP_OK;
}

esp_err_t rtp_session_init(rtp_session_t* session, uint32_t local_ip) {
    memset(session, 0, sizeof(*session));
    session->ssrc = esp_random();
    session->seq = (uint16_t)(esp_random() & 0xFFFF);
    session->timestamp_step = TICKS_PER_FRAME_30FPS;
    session->active = false;

    session->sock_fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (session->sock_fd < 0) {
        ESP_LOGE(TAG, "UDP socket create failed: errno %d", errno);
        return ESP_FAIL;
    }

    /* Bind to the interface local IP (0 = INADDR_ANY) on an ephemeral port
     * so SETUP can advertise a valid server_port and RTP egress uses the
     * same interface as the RTSP TCP connection (ETH or WiFi). */
    struct sockaddr_in local = {
        .sin_family = AF_INET,
        .sin_addr.s_addr = local_ip,
        .sin_port = 0,
    };
    if (bind(session->sock_fd, (struct sockaddr*)&local, sizeof(local)) < 0) {
        ESP_LOGE(TAG, "UDP bind failed: errno %d", errno);
        close(session->sock_fd);
        session->sock_fd = -1;
        return ESP_FAIL;
    }

    /* Keep the send buffer small (64KB) so queued datagrams do not add
     * end-to-end latency; the whole frame is handed to lwIP in one burst and
     * the rtx task has the rest of the frame period to idle while the C5
     * drains its TX queue. */
    int sndbuf = 65536;  /* 64KB */
    setsockopt(session->sock_fd, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));

    ESP_LOGI(TAG, "RTP session initialized (SSRC=0x%08lx)", (unsigned long)session->ssrc);
    return ESP_OK;
}

void rtp_session_set_dest(rtp_session_t* session, uint32_t client_ip, uint16_t client_port) {
    memset(&session->dest, 0, sizeof(session->dest));
    session->dest.sin_family = AF_INET;
    session->dest.sin_addr.s_addr = client_ip;
    session->dest.sin_port = htons(client_port);

    ESP_LOGI(TAG, "RTP dest: %d.%d.%d.%d:%d", (client_ip) & 0xFF, (client_ip >> 8) & 0xFF,
             (client_ip >> 16) & 0xFF, (client_ip >> 24) & 0xFF, client_port);
}

void rtp_session_set_pace(rtp_session_t* session, bool enable) {
    if (session) {
        session->pace_tx = enable;
        session->pace_cnt = 0;
    }
}

void rtp_session_set_fps(rtp_session_t* session, uint8_t fps) {
    if (fps > 0) {
        session->timestamp_step = 90000U / fps;
    }
}

void rtp_session_start(rtp_session_t* session) {
    session->active = true;
    ESP_LOGI(TAG, "RTP streaming started");
}

void rtp_session_stop(rtp_session_t* session) {
    session->active = false;
    ESP_LOGI(TAG, "RTP streaming stopped");
}

esp_err_t rtp_send_h264_frame(rtp_session_t* session, const uint8_t* frame, size_t len) {
    if (!session->active) {
        return ESP_ERR_INVALID_STATE;
    }

    /* Derive the 90kHz RTP timestamp from wall clock instead of assuming the
     * configured FPS. When the capture/encode pipeline runs at ~20fps while
     * configured for 30fps, a fixed 3000-tick step makes the RTP presentation
     * timeline run slow (1.5x), causing late-frame drops and growing jitter
     * buffer latency in VLC. Wall-clock timestamps stay correct at any FPS. */
    session->timestamp = (uint32_t)((uint64_t)esp_timer_get_time() * 90 / 1000);

    /*
     * Parse Annex-B stream into individual NAL units.
     * A typical H.264 frame contains: SPS, PPS, then one or more slice NALs.
     */
    const uint8_t* p = frame;
    size_t remaining = len;
    const uint8_t* nal;
    size_t nal_len;

    /* Collect all NAL start positions first to know which is last */
    typedef struct {
        const uint8_t* ptr;
        size_t len;
    } nal_info_t;
    nal_info_t nals[16]; /* Enough for SPS+PPS+slices */
    int nal_count = 0;

    while (remaining > 0 && nal_count < 16) {
        nal = find_next_nal(p, remaining, &nal_len);
        if (!nal || nal_len == 0)
            break;
        nals[nal_count].ptr = nal;
        nals[nal_count].len = nal_len;
        nal_count++;
        size_t consumed = (nal + nal_len) - p;
        p += consumed;
        remaining -= consumed;
    }

    /* Send each NAL. Abort the frame on the first failed datagram: a partial
     * NAL/frame cannot be decoded and sending the rest only wastes airtime. */
    for (int i = 0; i < nal_count; i++) {
        bool last = (i == nal_count - 1);
        esp_err_t err;
        if (nals[i].len <= RTP_MTU) {
            err = send_single_nal(session, nals[i].ptr, nals[i].len, last);
        } else {
            err = send_fua_nal(session, nals[i].ptr, nals[i].len, last);
        }
        if (err != ESP_OK) {
            return ESP_FAIL;
        }
    }

    return ESP_OK;
}

void rtp_session_close(rtp_session_t* session) {
    session->active = false;
    if (session->sock_fd >= 0) {
        close(session->sock_fd);
        session->sock_fd = -1;
    }
    ESP_LOGI(TAG, "RTP session closed");
}
