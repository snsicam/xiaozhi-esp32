/*
 * SPDX-FileCopyrightText: 2025-2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Minimal RTSP 1.0 server (RFC 2326) for dual-stream H.264 over RTP.
 *
 * URLs:
 *   rtsp://<ip>/ch0/stream0  main stream (1920x1080)
 *   rtsp://<ip>/ch0/stream1  sub stream  (640x480)
 *
 * Up to RTSP_MAX_CLIENTS concurrent clients with UDP unicast RTP transport.
 * Each client is bound to one stream on SETUP; frames are supplied by
 * rtsp_server_broadcast_h264() from the dual-stream capture/encode pipeline.
 */

#include "rtsp_server.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "rtp_sender.h"
#include "wifi_init.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_heap_caps.h"

static const char* TAG = "rtsp";

static void send_status(int fd, int cseq, uint32_t session_id, const char* status);

#define RTSP_PORT CONFIG_RTSP_PORT
#define RTSP_BUF_SIZE 1024
/* Task stacks live in PSRAM via xTaskCreateStatic so the RTSP server does
 * not consume precious internal SRAM. RTSP handling is not latency-critical
 * (recv blocks on socket, parsing is light), so PSRAM stack access overhead
 * is acceptable. This frees ~16KB internal SRAM for the audio engine,
 * lwIP and ESP-Hosted RPC tasks. Exception: rtsp_client_task needs an
 * internal-RAM stack because SET_PARAMETER persists parameters to NVS and
 * flash writes disable cache (see allocation in rtsp_server_accept_loop). */
#define RTSP_STACK_SIZE 8192
/* Client stack must be 8KB: the control task now also drives rtx_start()
 * (malloc + semaphore + xTaskCreateStatic) and the disconnect cleanup
 * (heap_caps_free/vSemaphoreDelete + several ESP_LOG calls). The log
 * formatter (_vfiprintf_r) alone needs ~500B; combined with the 768B
 * response buffers in handle_describe, 4KB overflowed (seen as
 * "stack overflow in task rtsp_client" during TEARDOWN). */
#define RTSP_CLIENT_STACK_SIZE 8192
#define RTSP_TASK_PRIO 10
/* Max simultaneous RTSP control connections (4 x 8KB internal stacks for
 * rtsp_client_task, remaining stacks in PSRAM). */
#define RTSP_MAX_CLIENTS 4

/* RTSP session state */
typedef enum {
    RTSP_STATE_INIT,
    RTSP_STATE_READY,
    RTSP_STATE_PLAYING,
} rtsp_state_t;

/* Per-client TX frame queue depth. A transient WiFi/SDIO stall (client power
 * save, air retry, SDIO backpressure) can hold one rtx frame send past the
 * 33ms frame period; with a single slot that dropped a whole P frame and
 * corrupted every following P frame until the next IDR (visible mosaic).
 * Twelve queued frames (~400ms at 30fps) absorb paced I-frame bursts (up to
 * ~135ms) without flushing the queue and waiting for a natural IDR. Frames
 * are shared ref-counted allocations, so depth costs only held references,
 * not 12 fixed frame buffers per client. */
#define RTSP_TX_QUEUE_DEPTH 12

/* Shared, reference-counted coded frame. Allocated per stream frame and
 * referenced by every client queue it enters, so PSRAM cost is one copy per
 * stream frame rather than one fixed 1MB buffer per client. */
typedef struct {
    uint32_t refcnt;
    size_t len;
    bool idr;
    uint8_t data[];
} rtsp_tx_frame_t;

static void tx_frame_release(rtsp_tx_frame_t* f) {
    if (!f) {
        return;
    }
    if (__atomic_sub_fetch(&f->refcnt, 1, __ATOMIC_ACQ_REL) == 0) {
        heap_caps_free(f);
    }
}

/* Per-client RTSP + RTP session */
typedef struct {
    rtp_session_t rtp;
    rtsp_state_t state;
    uint32_t session_id;
    int client_fd;
    struct sockaddr_in peer;
    int stream_id;
    bool in_use;
    /* PSRAM-allocated stack + static TCB for the control-channel task. */
    StackType_t* stack;
    StaticTask_t tcb;
    /* ---- Per-client RTP TX path (decouples slow clients from encode_task) --
     *
     * encode_task never calls sendto() directly. Instead it allocates one
     * shared rtsp_tx_frame_t per coded frame and enqueues it (non-blocking,
     * under tx_mutex) into every subscribed client's ring queue, then gives
     * tx_ready. The per-client rtx_task pops frames and sends them over RTP
     * with no lock held during sendto(). A slow client only backs up its own
     * queue. If the queue overflows, it is flushed and the client skips
     * non-IDR frames until the next IDR, so the decoder never sees a broken
     * P-frame reference chain. */
    rtsp_tx_frame_t* tx_q[RTSP_TX_QUEUE_DEPTH];
    uint8_t tx_head;               /* index of oldest queued frame */
    uint8_t tx_count;              /* number of queued frames */
    bool tx_wait_idr;              /* drop non-IDR until next keyframe */
    SemaphoreHandle_t tx_mutex;    /* protects tx_q/tx_count/tx_wait_idr */
    SemaphoreHandle_t tx_ready;    /* binary: frame queued */
    TaskHandle_t tx_task;
    StackType_t* tx_stack;         /* PSRAM stack for the TX task */
    StaticTask_t tx_tcb;
} rtsp_client_t;

static struct {
    rtsp_client_t clients[RTSP_MAX_CLIENTS];
    SemaphoreHandle_t clients_mutex;
} s_rtsp;

static volatile int s_playing_clients;
static volatile uint32_t s_tx_drop_count;
uint32_t rtsp_server_get_tx_drops(void) { return s_tx_drop_count; }
static volatile uint32_t s_tx_queue_overflows;
static volatile uint32_t s_tx_sent_frames;
static volatile uint32_t s_tx_slow_frames;
static volatile uint32_t s_tx_send_max_us;

void rtsp_server_get_tx_stats(rtsp_tx_stats_t* out) {
    if (!out) {
        return;
    }
    out->drops = s_tx_drop_count;
    out->overflows = s_tx_queue_overflows;
    out->sent = s_tx_sent_frames;
    out->slow_frames = s_tx_slow_frames;
    out->max_send_us = s_tx_send_max_us;
}

static rtsp_playing_changed_cb s_on_playing_changed;
static rtsp_param_handlers_t s_param_handlers;
static void* s_on_playing_ctx;
static TaskHandle_t s_listen_task;

/* ---- Client table helpers ----------------------------------------------- */

/* Returns true when the aggregate PLAYING state changed; caller must invoke
 * s_on_playing_changed only AFTER releasing clients_mutex to avoid deadlock. */
static bool update_playing_count_locked(void) {
    int n = 0;
    for (int i = 0; i < RTSP_MAX_CLIENTS; i++) {
        if (s_rtsp.clients[i].in_use && s_rtsp.clients[i].state == RTSP_STATE_PLAYING) {
            n++;
        }
    }
    bool was_playing = s_playing_clients > 0;
    s_playing_clients = n;
    return was_playing != (n > 0);
}

static void notify_playing_changed(bool changed) {
    if (changed && s_on_playing_changed) {
        s_on_playing_changed(s_on_playing_ctx, s_playing_clients > 0);
    }
}

/* Drop every queued frame for a client. Caller must hold c->tx_mutex. */
static void tx_queue_flush_locked(rtsp_client_t* c) {
    for (int i = 0; i < c->tx_count; i++) {
        int idx = (c->tx_head + i) % RTSP_TX_QUEUE_DEPTH;
        tx_frame_release(c->tx_q[idx]);
        c->tx_q[idx] = NULL;
    }
    c->tx_head = 0;
    c->tx_count = 0;
}

/* Per-client RTP TX task: sends queued frames in order without holding
 * tx_mutex during sendto(), so encode_task never waits on a slow client.
 *
 * Exits when the client leaves PLAYING state or disconnects. */
static void rtx_task(void* arg) {
    rtsp_client_t* c = (rtsp_client_t*)arg;
    uint32_t sid = c->session_id;
    ESP_LOGI(TAG, "rtx_task started (session=%08lx)", (unsigned long)sid);
    while (c->in_use && c->state == RTSP_STATE_PLAYING) {
        if (xSemaphoreTake(c->tx_ready, pdMS_TO_TICKS(500)) != pdTRUE) {
            continue;  /* timeout: re-check state */
        }
        /* Drain every queued frame before blocking again; tx_ready is a
         * binary semaphore re-given by broadcast() on each enqueue, so a
         * frame arriving while we send cannot be missed. */
        while (c->in_use && c->state == RTSP_STATE_PLAYING && c->rtp.active) {
            rtsp_tx_frame_t* f = NULL;
            xSemaphoreTake(c->tx_mutex, portMAX_DELAY);
            if (c->tx_count > 0) {
                f = c->tx_q[c->tx_head];
                c->tx_q[c->tx_head] = NULL;
                c->tx_head = (uint8_t)((c->tx_head + 1) % RTSP_TX_QUEUE_DEPTH);
                c->tx_count--;
            }
            xSemaphoreGive(c->tx_mutex);
            if (!f) {
                break;
            }
            int64_t t0 = esp_timer_get_time();
            esp_err_t send_ret = rtp_send_h264_frame(&c->rtp, f->data, f->len);
            uint32_t send_us = (uint32_t)(esp_timer_get_time() - t0);
            tx_frame_release(f);
            s_tx_sent_frames++;
            uint32_t prev_max = s_tx_send_max_us;
            while (send_us > prev_max &&
                   !__atomic_compare_exchange_n(&s_tx_send_max_us, &prev_max, send_us, false,
                                                __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {
            }
            /* A send longer than one frame period (~33ms at 30fps) explains a
             * queue build-up; track how often it happens. */
            if (send_us > 33000) {
                s_tx_slow_frames++;
            }
            if (send_ret == ESP_FAIL) {
                /* Frame was only partially transmitted, so the decoder lost
                 * this reference frame. Every queued P frame depends on it;
                 * flush and wait for the next natural IDR. Do not force an
                 * extra IDR here: the failure means the link is congested and
                 * an IDR burst would worsen it. */
                uint8_t queued;
                xSemaphoreTake(c->tx_mutex, portMAX_DELAY);
                queued = c->tx_count;
                s_tx_drop_count += queued;
                tx_queue_flush_locked(c);
                c->tx_wait_idr = true;
                xSemaphoreGive(c->tx_mutex);
                ESP_LOGW(TAG, "TX send failed (session=%08lx): flush %u queued frames, tx_wait_idr=true (drops=%lu)",
                         (unsigned long)sid, (unsigned)queued, (unsigned long)s_tx_drop_count);
            }
        }
    }
    /* Free any frames left in the queue when leaving PLAYING. */
    xSemaphoreTake(c->tx_mutex, portMAX_DELAY);
    tx_queue_flush_locked(c);
    xSemaphoreGive(c->tx_mutex);
    /* Nothing below may touch c: setting tx_task=NULL lets the accept loop
     * reclaim this slot's static PSRAM stack/TCB immediately. */
    c->tx_task = NULL;
    ESP_LOGI(TAG, "rtx_task exited (session=%08lx)", (unsigned long)sid);
    vTaskDelete(NULL);
}

/* Allocate (once) the TX queue semaphores + PSRAM stack + task for a client. */
static void rtx_start(rtsp_client_t* c) {
    if (!c->tx_mutex) {
        c->tx_mutex = xSemaphoreCreateMutex();
    }
    if (!c->tx_ready) {
        c->tx_ready = xSemaphoreCreateBinary();
    }
    if (!c->tx_stack) {
        c->tx_stack = heap_caps_malloc(RTSP_CLIENT_STACK_SIZE * sizeof(StackType_t),
                                        MALLOC_CAP_SPIRAM);
    }
    if (!c->tx_mutex || !c->tx_ready || !c->tx_stack || c->tx_task) {
        ESP_LOGW(TAG, "rtx_start: incomplete resources (mtx=%p rd=%p stack=%p task=%p)",
                 c->tx_mutex, c->tx_ready, c->tx_stack, c->tx_task);
        return;
    }
    c->tx_task = xTaskCreateStatic(rtx_task, "rtx", RTSP_CLIENT_STACK_SIZE, c, RTSP_TASK_PRIO,
                                   c->tx_stack, &c->tx_tcb);
}

/* Return true when the Annex-B frame contains an IDR slice (NAL type 5). */
static bool h264_contains_idr(const uint8_t* data, size_t len) {
    for (size_t i = 0; i + 2 < len;) {
        if (data[i] == 0 && data[i + 1] == 0) {
            if (data[i + 2] == 1) {
                if (i + 3 < len && (data[i + 3] & 0x1F) == 5) {
                    return true;
                }
                i += 3;
                continue;
            }
            if (i + 4 < len && data[i + 2] == 0 && data[i + 3] == 1) {
                if ((data[i + 4] & 0x1F) == 5) {
                    return true;
                }
                i += 4;
                continue;
            }
        }
        i++;
    }
    return false;
}

/* Send one H.264 frame to every PLAYING client subscribed to @p stream_id.
 *
 * Non-blocking w.r.t. sending: one shared copy of the frame is allocated and
 * its pointer enqueued into each matching client's TX ring; sendto() happens
 * on each client's rtx_task. If a client's queue is full, the queue is
 * flushed and that client resumes at the next IDR instead of decoding
 * orphaned P frames. */
void rtsp_server_broadcast_h264(uint8_t stream_id, const uint8_t* frame, size_t len) {
    if (stream_id >= RTSP_STREAM_COUNT || !frame || len == 0 || !s_rtsp.clients_mutex) {
        return;
    }
    rtsp_tx_frame_t* f = NULL;
    xSemaphoreTake(s_rtsp.clients_mutex, portMAX_DELAY);
    for (int i = 0; i < RTSP_MAX_CLIENTS; i++) {
        rtsp_client_t* c = &s_rtsp.clients[i];
        if (!(c->in_use && c->stream_id == (int)stream_id && c->state == RTSP_STATE_PLAYING &&
              c->rtp.active)) {
            continue;
        }
        if (!c->tx_mutex || !c->tx_ready || !c->tx_task) {
            continue;
        }
        if (!f) {
            f = heap_caps_malloc(sizeof(*f) + len, MALLOC_CAP_SPIRAM);
            if (!f) {
                ESP_LOGW(TAG, "tx frame alloc failed (%u bytes)", (unsigned)len);
                s_tx_drop_count++;
                continue;
            }
            f->refcnt = 1;  /* producer reference */
            f->len = len;
            f->idr = h264_contains_idr(frame, len);
            memcpy(f->data, frame, len);
        }

        uint8_t flushed = 0;
        bool queue_full = false;
        xSemaphoreTake(c->tx_mutex, portMAX_DELAY);
        if (c->tx_count >= RTSP_TX_QUEUE_DEPTH) {
            /* Client rtx_task is more than RTSP_TX_QUEUE_DEPTH frames behind:
             * flush stale frames and resynchronise at the next IDR. Sending
             * later P frames after dropping one would keep the decoder
             * corrupt until the next natural IDR anyway. */
            s_tx_queue_overflows++;
            flushed = c->tx_count;
            s_tx_drop_count += flushed;
            tx_queue_flush_locked(c);
            c->tx_wait_idr = true;
            queue_full = true;
        }
        bool accept = true;
        if (c->tx_wait_idr) {
            if (f->idr) {
                c->tx_wait_idr = false;
            } else {
                accept = false;
                s_tx_drop_count++;
            }
        }
        if (accept) {
            int tail = (c->tx_head + c->tx_count) % RTSP_TX_QUEUE_DEPTH;
            c->tx_q[tail] = f;
            c->tx_count++;
            __atomic_add_fetch(&f->refcnt, 1, __ATOMIC_RELAXED);
            xSemaphoreGive(c->tx_ready);
        }
        xSemaphoreGive(c->tx_mutex);
        if (queue_full) {
            ESP_LOGW(TAG, "TX queue full (depth=%u, session=%08lx): flush %u queued frames, tx_wait_idr=true (ovf=%lu, drops=%lu)",
                     (unsigned)RTSP_TX_QUEUE_DEPTH, (unsigned long)c->session_id,
                     (unsigned)flushed, (unsigned long)s_tx_queue_overflows,
                     (unsigned long)s_tx_drop_count);
        }
    }
    xSemaphoreGive(s_rtsp.clients_mutex);
    /* Drop the producer reference; frees the frame if no client kept it. */
    tx_frame_release(f);
}

void rtsp_server_set_fps(uint8_t fps) {
    if (fps == 0 || !s_rtsp.clients_mutex) {
        return;
    }
    xSemaphoreTake(s_rtsp.clients_mutex, portMAX_DELAY);
    for (int i = 0; i < RTSP_MAX_CLIENTS; i++) {
        if (s_rtsp.clients[i].in_use && s_rtsp.clients[i].rtp.sock_fd >= 0) {
            rtp_session_set_fps(&s_rtsp.clients[i].rtp, fps);
        }
    }
    xSemaphoreGive(s_rtsp.clients_mutex);
}

/* ---- RTSP protocol helpers ---------------------------------------------- */

static int rtsp_get_cseq(const char* request) {
    const char* p = strstr(request, "CSeq:");
    if (!p)
        p = strstr(request, "cseq:");
    if (!p)
        return 0;
    return atoi(p + 5);
}

static const char* find_substr(const char* hay, size_t hay_len, const char* needle) {
    size_t n = strlen(needle);
    if (n > hay_len) {
        return NULL;
    }
    for (size_t i = 0; i + n <= hay_len; i++) {
        if (memcmp(hay + i, needle, n) == 0) {
            return hay + i;
        }
    }
    return NULL;
}

/* Extract the request-target (URI) from the request line */
static const char* get_request_uri(const char* request, size_t* uri_len) {
    const char* sp1 = strchr(request, ' ');
    if (!sp1)
        return NULL;
    const char* uri = sp1 + 1;
    const char* sp2 = strchr(uri, ' ');
    if (!sp2)
        return NULL;
    *uri_len = (size_t)(sp2 - uri);
    return uri;
}

/* Map any URI variant (/ch0/stream0, rtsp://ip/ch0/stream0/track1, ...) */
static int parse_stream_uri(const char* uri, size_t uri_len) {
    if (find_substr(uri, uri_len, "/ch0/stream0")) {
        return RTSP_STREAM_MAIN;
    }
#if CONFIG_RTSP_SUB_STREAM_ENABLE
    if (find_substr(uri, uri_len, "/ch0/stream1")) {
        return RTSP_STREAM_SUB;
    }
#endif
    return -1;
}

/* SET/GET_PARAMETER URI: /ch0/stream0, /ch0/stream1, or /ch0[/control] for all streams */
static uint8_t parse_parameter_stream_mask(const char* request) {
    size_t uri_len = 0;
    const char* uri = get_request_uri(request, &uri_len);
    if (!uri) {
        return 0;
    }
    if (find_substr(uri, uri_len, "/ch0/stream0")) {
        return 1U << RTSP_STREAM_MAIN;
    }
#if CONFIG_RTSP_SUB_STREAM_ENABLE
    if (find_substr(uri, uri_len, "/ch0/stream1")) {
        return 1U << RTSP_STREAM_SUB;
    }
#endif
    if (find_substr(uri, uri_len, "/ch0/control") || find_substr(uri, uri_len, "/ch0")) {
        return (1U << RTSP_STREAM_COUNT) - 1U;
    }
    return 0;
}

/* Locate the message body in a heap-allocated, NUL-terminated request buffer. */
static char* get_request_body(char* request) {
    char* sep = strstr(request, "\r\n\r\n");
    size_t skip = 4;
    if (!sep) {
        sep = strstr(request, "\n\n");
        skip = 2;
    }
    if (!sep) {
        return NULL;
    }
    char* body = sep + skip;
    const char* cl = strstr(request, "Content-Length:");
    if (!cl) {
        cl = strstr(request, "content-length:");
    }
    if (!cl) {
        return NULL;
    }
    long len = strtol(cl + 15, NULL, 10);
    if (len <= 0 || body[0] == '\0') {
        return NULL;
    }
    return body;
}

static bool get_local_addr(int fd, struct sockaddr_in* local) {
    socklen_t len = sizeof(*local);
    memset(local, 0, sizeof(*local));
    return getsockname(fd, (struct sockaddr*)local, &len) == 0 && local->sin_family == AF_INET;
}

static void get_local_ip(int fd, char* buf, size_t buflen) {
    struct sockaddr_in local;
    if (get_local_addr(fd, &local)) {
        esp_ip4_addr_t ip = {.addr = local.sin_addr.s_addr};
        esp_ip4addr_ntoa(&ip, buf, buflen);
        return;
    }
    snprintf(buf, buflen, "0.0.0.0");
}

static int send_response(int fd, const char* resp) { return send(fd, resp, strlen(resp), 0); }

static void __attribute__((noinline)) handle_options(int fd, int cseq) {
    char resp[256];
    snprintf(resp, sizeof(resp),
             "RTSP/1.0 200 OK\r\n"
             "CSeq: %d\r\n"
             "Public: OPTIONS, DESCRIBE, SETUP, PLAY, TEARDOWN, GET_PARAMETER, SET_PARAMETER\r\n"
             "\r\n",
             cseq);
    send_response(fd, resp);
}

/* VLC and live555 use GET_PARAMETER / SET_PARAMETER as session keepalive */
static void __attribute__((noinline)) handle_keepalive(int fd, int cseq, uint32_t session_id) {
    char resp[256];
    snprintf(resp, sizeof(resp),
             "RTSP/1.0 200 OK\r\n"
             "CSeq: %d\r\n"
             "Session: %08lx\r\n"
             "\r\n",
             cseq, (unsigned long)session_id);
    send_response(fd, resp);
}

static void __attribute__((noinline)) handle_describe(int fd, int cseq, const char* request) {
    size_t uri_len = 0;
    const char* uri = get_request_uri(request, &uri_len);
    int stream_id = uri ? parse_stream_uri(uri, uri_len) : -1;

    /* Log the requested URI for debugging (VLC/firewall issues often
     * manifest as mismatched paths). Default to main stream (0) when the
     * URI is empty or unrecognized, matching esp32p4-uvc-video's behavior. */
    if (uri && uri_len > 0) {
        char uri_copy[128];
        size_t copy_len = uri_len < sizeof(uri_copy) - 1 ? uri_len : sizeof(uri_copy) - 1;
        memcpy(uri_copy, uri, copy_len);
        uri_copy[copy_len] = '\0';
        ESP_LOGI(TAG, "DESCRIBE URI: %s (stream_id=%d)", uri_copy, stream_id);
    } else {
        ESP_LOGW(TAG, "DESCRIBE: no URI parsed (stream_id=-1), defaulting to stream0");
    }
#if !CONFIG_RTSP_SUB_STREAM_ENABLE
    if (uri && find_substr(uri, uri_len, "/ch0/stream1")) {
        send_status(fd, cseq, 0, "404 Not Found");
        return;
    }
#endif
    if (stream_id < 0) {
        stream_id = 0;  /* default to main stream */
    }

    char local_ip[32];
    get_local_ip(fd, local_ip, sizeof(local_ip));

    char sdp[320];
    int sdp_len = snprintf(sdp, sizeof(sdp),
                           "v=0\r\n"
                           "o=- 0 0 IN IP4 %s\r\n"
                           "s=ESP32-P4 Camera stream%d\r\n"
                           "t=0 0\r\n"
                           "m=video 0 RTP/AVP 96\r\n"
                           "c=IN IP4 %s\r\n"
                           "a=rtpmap:96 H264/90000\r\n"
                           "a=fmtp:96 packetization-mode=1\r\n"
                           "a=control:track1\r\n",
                           local_ip, stream_id, local_ip);

    char resp[768];
    int resp_len = snprintf(resp, sizeof(resp),
                            "RTSP/1.0 200 OK\r\n"
                            "CSeq: %d\r\n"
                            "Content-Type: application/sdp\r\n"
                            "Content-Length: %d\r\n"
                            "\r\n"
                            "%s",
                            cseq, sdp_len, sdp);
    if (resp_len > 0) {
        send_response(fd, resp);
    }
}

/* Parse "Transport: ... client_port=5000-5001" */
static uint16_t parse_client_port(const char* request) {
    const char* p = strstr(request, "client_port=");
    if (!p)
        return 0;
    return (uint16_t)atoi(p + 12);
}

static void __attribute__((noinline)) handle_setup(rtsp_client_t* c, int fd, int cseq,
                                                   const char* request,
                                                   struct sockaddr_in* client_addr) {
    uint16_t client_port = parse_client_port(request);
    if (client_port == 0) {
        char resp[256];
        snprintf(resp, sizeof(resp),
                 "RTSP/1.0 461 Unsupported Transport\r\n"
                 "CSeq: %d\r\n\r\n",
                 cseq);
        send_response(fd, resp);
        return;
    }

    size_t uri_len = 0;
    const char* uri = get_request_uri(request, &uri_len);
    int stream_id = uri ? parse_stream_uri(uri, uri_len) : -1;
    if (stream_id < 0) {
        stream_id = c->stream_id; /* Some clients send "track1" relative URI */
    }
    if (stream_id < 0) {
        char resp[256];
        snprintf(resp, sizeof(resp),
                 "RTSP/1.0 404 Not Found\r\n"
                 "CSeq: %d\r\n\r\n",
                 cseq);
        send_response(fd, resp);
        return;
    }

    /* Create this client's RTP socket bound to the RTSP connection's local IP
     * so media leaves through the same interface (Ethernet or WiFi). */
    if (c->rtp.sock_fd < 0) {
        struct sockaddr_in local;
        uint32_t local_ip = get_local_addr(fd, &local) ? local.sin_addr.s_addr : 0;
        if (rtp_session_init(&c->rtp, local_ip) != ESP_OK) {
            char resp[256];
            snprintf(resp, sizeof(resp),
                     "RTSP/1.0 500 Internal Server Error\r\n"
                     "CSeq: %d\r\n\r\n",
                     cseq);
            send_response(fd, resp);
            return;
        }
        rtp_session_set_pace(&c->rtp, wifi_sta_is_local_ip(local_ip));
        rtp_session_set_fps(&c->rtp, RTSP_DEFAULT_FPS);
    }

    xSemaphoreTake(s_rtsp.clients_mutex, portMAX_DELAY);
    rtp_session_set_dest(&c->rtp, client_addr->sin_addr.s_addr, client_port);
    c->session_id = esp_random();
    c->stream_id = stream_id;
    uint32_t sid = c->session_id;
    c->state = RTSP_STATE_READY;
    xSemaphoreGive(s_rtsp.clients_mutex);

    struct sockaddr_in local;
    socklen_t local_len = sizeof(local);
    getsockname(c->rtp.sock_fd, (struct sockaddr*)&local, &local_len);
    uint16_t server_port = ntohs(local.sin_port);

    char resp[512];
    snprintf(resp, sizeof(resp),
             "RTSP/1.0 200 OK\r\n"
             "CSeq: %d\r\n"
             "Transport: RTP/AVP;unicast;client_port=%d-%d;server_port=%d-%d\r\n"
             "Session: %08lx\r\n"
             "\r\n",
             cseq, client_port, client_port + 1, server_port, server_port + 1, (unsigned long)sid);
    send_response(fd, resp);

    ESP_LOGI(TAG, "SETUP stream%d: client_port=%d, session=%08lx", stream_id, client_port,
             (unsigned long)sid);
}

static void __attribute__((noinline)) handle_play(rtsp_client_t* c, int fd, int cseq) {
    xSemaphoreTake(s_rtsp.clients_mutex, portMAX_DELAY);
    if (c->state != RTSP_STATE_READY && c->state != RTSP_STATE_PLAYING) {
        xSemaphoreGive(s_rtsp.clients_mutex);
        char resp[256];
        snprintf(resp, sizeof(resp),
                 "RTSP/1.0 455 Method Not Valid in This State\r\n"
                 "CSeq: %d\r\n\r\n",
                 cseq);
        send_response(fd, resp);
        return;
    }
    if (c->stream_id < 0) {
        xSemaphoreGive(s_rtsp.clients_mutex);
        char resp[256];
        snprintf(resp, sizeof(resp),
                 "RTSP/1.0 454 Session Not Found\r\n"
                 "CSeq: %d\r\n\r\n",
                 cseq);
        send_response(fd, resp);
        return;
    }

    rtp_session_start(&c->rtp);
    c->state = RTSP_STATE_PLAYING;
    /* A new PLAY starts from a clean queue; the forced IDR below gives the
     * client a decodable start point. */
    if (c->tx_mutex) {
        xSemaphoreTake(c->tx_mutex, portMAX_DELAY);
        tx_queue_flush_locked(c);
        c->tx_wait_idr = false;
        xSemaphoreGive(c->tx_mutex);
    }
    bool changed = update_playing_count_locked();
    uint32_t sid = c->session_id;
    int playing = s_playing_clients;
    xSemaphoreGive(s_rtsp.clients_mutex);

    /* Start this client's dedicated RTP TX task. From now on, broadcast()
     * enqueues frames into c->tx_q and signals c->tx_ready; sendto() runs
     * on this task only, so a slow client cannot stall encode_task. */
    rtx_start(c);

    char resp[256];
    snprintf(resp, sizeof(resp),
             "RTSP/1.0 200 OK\r\n"
             "CSeq: %d\r\n"
             "Session: %08lx\r\n"
             "\r\n",
             cseq, (unsigned long)sid);
    send_response(fd, resp);

    /* Force the next coded frame to IDR for every new PLAYING client.
     *
     * This mirrors the esp32p4-uvc-video project, where a freshly opened
     * encoder naturally emits an IDR (SPS/PPS + keyframe) as its first
     * output — so a client that just sent PLAY can start decoding
     * immediately. Here the encoder is long-lived and free-runs on its GOP,
     * so without this the new client would only receive P-frames until the
     * next natural IDR, which:
     *   1. Shows up as several seconds of black screen (client waits for a
     *      decodable start point).
     *   2. Inflates end-to-end latency (client-side jitter buffer must
     *      absorb until the first IDR arrives).
     *
     * force_idr() only sets a flag; encode_task() applies it at the next
     * frame boundary (within ~33ms at 30fps). If the pipeline is not yet
     * running (changed==true), pipeline_start() will launch encode_task,
     * whose first loop iteration picks the flag up and forces IDR on the
     * very first encoded pair. */
    if (s_param_handlers.force_idr) {
        (void)s_param_handlers.force_idr();
    }

    notify_playing_changed(changed);
    ESP_LOGI(TAG, "PLAY stream%d: session=%08lx, active clients=%d", c->stream_id,
             (unsigned long)sid, playing);
}

static void __attribute__((noinline)) handle_teardown(rtsp_client_t* c, int fd, int cseq) {
    xSemaphoreTake(s_rtsp.clients_mutex, portMAX_DELAY);
    rtp_session_stop(&c->rtp);
    c->state = RTSP_STATE_INIT;
    bool changed = update_playing_count_locked();
    int playing = s_playing_clients;
    xSemaphoreGive(s_rtsp.clients_mutex);

    /* Wake rtx_task so it re-checks state; since state != PLAYING it will
     * skip sending. Keep in_use=true so the same TCP connection can
     * re-SETUP+PLAY (broadcast's in_use check must still pass). rtx_task
     * itself is fully torn down only in rtsp_client_task's disconnect
     * cleanup. */
    if (c->tx_mutex) {
        xSemaphoreTake(c->tx_mutex, portMAX_DELAY);
        tx_queue_flush_locked(c);
        xSemaphoreGive(c->tx_mutex);
    }
    if (c->tx_ready) {
        xSemaphoreGive(c->tx_ready);
    }

    char resp[256];
    snprintf(resp, sizeof(resp),
             "RTSP/1.0 200 OK\r\n"
             "CSeq: %d\r\n\r\n",
             cseq);
    send_response(fd, resp);

    notify_playing_changed(changed);
    ESP_LOGI(TAG, "TEARDOWN: session ended (active clients=%d)", playing);
}

static void send_status(int fd, int cseq, uint32_t session_id, const char* status) {
    char resp[256];
    snprintf(resp, sizeof(resp),
             "RTSP/1.0 %s\r\n"
             "CSeq: %d\r\n"
             "Session: %08lx\r\n"
             "\r\n",
             status, cseq, (unsigned long)session_id);
    send_response(fd, resp);
}

static void __attribute__((noinline)) handle_get_parameter(rtsp_client_t* c, int fd, int cseq,
                                                           char* request) {
    if (!s_param_handlers.get_params) {
        handle_keepalive(fd, cseq, c->session_id);
        return;
    }
    uint8_t mask = parse_parameter_stream_mask(request);
    if (mask == 0) {
        send_status(fd, cseq, c->session_id, "404 Not Found");
        return;
    }
    uint8_t stream = (mask & (1U << RTSP_STREAM_MAIN)) ? RTSP_STREAM_MAIN : RTSP_STREAM_SUB;
    video_rtsp_enc_params_t params = {0};
    if (s_param_handlers.get_params(stream, &params) != ESP_OK) {
        send_status(fd, cseq, c->session_id, "503 Service Unavailable");
        return;
    }

    char body[256];
    int body_len = rtsp_params_format(&params, stream, body, sizeof(body));
    if (body_len <= 0) {
        send_status(fd, cseq, c->session_id, "500 Internal Server Error");
        return;
    }
    char resp[512];
    int resp_len = snprintf(resp, sizeof(resp),
                            "RTSP/1.0 200 OK\r\n"
                            "CSeq: %d\r\n"
                            "Session: %08lx\r\n"
                            "Content-Type: text/parameters\r\n"
                            "Content-Length: %d\r\n"
                            "\r\n"
                            "%s",
                            cseq, (unsigned long)c->session_id, body_len, body);
    if (resp_len > 0) {
        send_response(fd, resp);
    }
}

static void __attribute__((noinline)) handle_set_parameter(rtsp_client_t* c, int fd, int cseq,
                                                           char* request) {
#if !CONFIG_RTSP_ENABLE_PARAM_CONTROL
    (void)request;
    send_status(fd, cseq, c->session_id, "405 Method Not Allowed");
    return;
#else
    uint8_t stream_mask = parse_parameter_stream_mask(request);
    if (stream_mask == 0) {
        send_status(fd, cseq, c->session_id, "404 Not Found");
        return;
    }
    char* body = get_request_body(request);
    if (!body || !s_param_handlers.set_params) {
        /* VLC/live555 use empty SET_PARAMETER as session keepalive. */
        handle_keepalive(fd, cseq, c->session_id);
        return;
    }

    video_rtsp_param_update_t upd = {0};
    char* line = body;
    while (line && *line) {
        char* eol = strpbrk(line, "\r\n");
        if (eol) {
            *eol = '\0';
        }
        rtsp_param_status_t st = rtsp_params_parse_line(line, stream_mask, &upd);
        if (st == RTSP_PARAM_BAD_REQUEST) {
            send_status(fd, cseq, c->session_id, "400 Bad Request");
            return;
        }
        if (st == RTSP_PARAM_NOT_IMPLEMENTED) {
            send_status(fd, cseq, c->session_id, "501 Not Implemented");
            return;
        }
        line = eol ? (eol + 1 + (eol[1] == '\n' ? 1 : 0)) : NULL;
        if (line && *line == '\0') {
            break;
        }
    }

    bool any_param = false;
    for (int i = 0; i < VIDEO_RTSP_STREAM_COUNT; i++) {
        any_param |= (upd.mask[i] != 0);
    }
    if (!any_param && !upd.force_idr) {
        handle_keepalive(fd, cseq, c->session_id);
        return;
    }

    if (upd.force_idr && s_param_handlers.force_idr) {
        esp_err_t err = s_param_handlers.force_idr();
        if (err == ESP_ERR_INVALID_STATE) {
            send_status(fd, cseq, c->session_id, "503 Service Unavailable");
            return;
        }
    }

    for (int i = 0; i < VIDEO_RTSP_STREAM_COUNT; i++) {
        if (upd.mask[i] == 0) {
            continue;
        }
        video_rtsp_enc_params_t params = {0};
        esp_err_t err = s_param_handlers.get_params(i, &params);
        if (err == ESP_ERR_INVALID_STATE) {
            send_status(fd, cseq, c->session_id, "503 Service Unavailable");
            return;
        }
        if (err != ESP_OK) {
            send_status(fd, cseq, c->session_id, "500 Internal Server Error");
            return;
        }
        if (upd.mask[i] & VIDEO_RTSP_FIELD_BITRATE) {
            params.bitrate = upd.stream[i].bitrate;
        }
        if (upd.mask[i] & VIDEO_RTSP_FIELD_FPS) {
            params.fps = upd.stream[i].fps;
        }
        if (upd.mask[i] & VIDEO_RTSP_FIELD_GOP) {
            params.gop = upd.stream[i].gop;
        }
        err = s_param_handlers.set_params(i, &params, true);
        if (err == ESP_ERR_INVALID_STATE) {
            send_status(fd, cseq, c->session_id, "503 Service Unavailable");
            return;
        }
        if (err == ESP_ERR_NOT_SUPPORTED) {
            send_status(fd, cseq, c->session_id, "501 Not Implemented");
            return;
        }
        if (err != ESP_OK) {
            send_status(fd, cseq, c->session_id, "400 Bad Request");
            return;
        }
    }

    handle_keepalive(fd, cseq, c->session_id);
#endif
}

/* ---- RTSP control task (one task per client) ---------------------------- */

static void rtsp_client_task(void* arg) {
    rtsp_client_t* c = (rtsp_client_t*)arg;
    int client_fd = c->client_fd;
    struct sockaddr_in client_addr = c->peer;
    char* buf = heap_caps_malloc(RTSP_BUF_SIZE + 1, MALLOC_CAP_SPIRAM);
    if (!buf) {
        ESP_LOGE(TAG, "Request buffer alloc failed");
        xSemaphoreTake(s_rtsp.clients_mutex, portMAX_DELAY);
        c->state = RTSP_STATE_INIT;
        c->client_fd = -1;
        c->in_use = false;
        (void)update_playing_count_locked();
        xSemaphoreGive(s_rtsp.clients_mutex);
        close(client_fd);
        /* Free PSRAM stack before deleting the static task. */
        heap_caps_free(c->stack);
        c->stack = NULL;
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(
        TAG, "Client connected from %d.%d.%d.%d:%d", ((uint8_t*)&client_addr.sin_addr.s_addr)[0],
        ((uint8_t*)&client_addr.sin_addr.s_addr)[1], ((uint8_t*)&client_addr.sin_addr.s_addr)[2],
        ((uint8_t*)&client_addr.sin_addr.s_addr)[3], ntohs(client_addr.sin_port));

    /* Control-channel recv timeout. During PLAY the RTSP control channel
     * is idle (media flows over RTP/UDP). VLC/LIVE555 sends GET_PARAMETER
     * heartbeats only on some builds/configs, so a short 60s timeout kills
     * perfectly healthy streams. Use a generous 5 min timeout: it still
     * reclaims genuinely dead peers (e.g. laptop sleeps) without dropping
     * active sessions. */
    struct timeval tv = {.tv_sec = 300, .tv_usec = 0};
    setsockopt(client_fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    /* Accumulate partial TCP segments until a full RTSP request
     * (\r\n\r\n terminator) arrives. TCP may split the request header
     * across multiple segments; parsing a partial buffer causes the
     * CSeq to be missing and the method to be unrecognized (405). */
    size_t buf_used = 0;
    while (1) {
        int n = recv(client_fd, buf + buf_used, RTSP_BUF_SIZE - 1 - buf_used, 0);
        if (n <= 0) {
            if (n == 0) {
                ESP_LOGI(TAG, "Client disconnected");
            } else {
                ESP_LOGW(TAG, "recv error: %d", errno);
            }
            break;
        }
        buf_used += n;
        buf[buf_used] = '\0';

        /* Wait for the full header (double CRLF) before parsing. */
        if (!strstr(buf, "\r\n\r\n")) {
            continue;
        }

        int cseq = rtsp_get_cseq(buf);
        ESP_LOGI(TAG, "RTSP request (%d bytes, CSeq=%d): %.120s", buf_used, cseq, buf);

        if (strncmp(buf, "OPTIONS", 7) == 0) {
            handle_options(client_fd, cseq);
        } else if (strncmp(buf, "DESCRIBE", 8) == 0) {
            size_t uri_len = 0;
            const char* uri = get_request_uri(buf, &uri_len);
            int sid = uri ? parse_stream_uri(uri, uri_len) : -1;
            if (sid >= 0) {
                c->stream_id = sid;
            }
            handle_describe(client_fd, cseq, buf);
        } else if (strncmp(buf, "SETUP", 5) == 0) {
            handle_setup(c, client_fd, cseq, buf, &client_addr);
        } else if (strncmp(buf, "PLAY", 4) == 0) {
            handle_play(c, client_fd, cseq);
        } else if (strncmp(buf, "GET_PARAMETER", 13) == 0) {
            handle_get_parameter(c, client_fd, cseq, buf);
        } else if (strncmp(buf, "SET_PARAMETER", 13) == 0) {
            handle_set_parameter(c, client_fd, cseq, buf);
        } else if (strncmp(buf, "TEARDOWN", 8) == 0) {
            handle_teardown(c, client_fd, cseq);
            break;
        } else {
            char resp[256];
            snprintf(resp, sizeof(resp),
                     "RTSP/1.0 405 Method Not Allowed\r\n"
                     "CSeq: %d\r\n\r\n",
                     cseq);
            send_response(client_fd, resp);
        }

        /* Reset buffer for the next RTSP request on this connection. */
        buf_used = 0;
    }

    /* Clean up on disconnect */
    xSemaphoreTake(s_rtsp.clients_mutex, portMAX_DELAY);
    c->state = RTSP_STATE_INIT;
    c->rtp.active = false;
    if (c->rtp.sock_fd >= 0) {
        rtp_session_close(&c->rtp);
        c->rtp.sock_fd = -1;
    }
    c->client_fd = -1;
    c->in_use = false;
    bool changed = update_playing_count_locked();
    xSemaphoreGive(s_rtsp.clients_mutex);

    /* Wake the rtx_task so it notices in_use=false and exits promptly
     * instead of waiting out its 500ms block on tx_ready. */
    if (c->tx_ready) {
        xSemaphoreGive(c->tx_ready);
    }
    /* Wait for rtx_task to actually exit before freeing tx_stack —
     * otherwise it could be mid-sendto() on a dangling stack. */
    for (int i = 0; i < 60 && c->tx_task; i++) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    notify_playing_changed(changed);
    heap_caps_free(buf);
    close(client_fd);
    /* NOTE: do NOT free c->stack here — it is this task's own running stack
     * (xTaskCreateStatic gave us c->stack). Freeing it while we are still
     * executing on it corrupts the frame (return address, locals) and shows
     * up as a bogus "stack overflow". All slot resources (c->stack,
     * tx_stack, semaphores) are reclaimed lazily when this slot is reused
     * in rtsp_server_accept_loop() — by then this task and its rtx_task have
     * both exited. */
    vTaskDelete(NULL);
}

static void rtsp_server_task(void* arg) {
    (void)arg;
    int listen_fd = -1;

    /* Retry socket/bind/listen forever instead of exiting: the interface
     * may not be fully ready on the first attempt (DHCP rebind, link flap).
     * Each failure backs off briefly so we do not spin. */
    while (listen_fd < 0) {
        listen_fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        if (listen_fd < 0) {
            ESP_LOGW(TAG, "Socket create failed: errno %d, retrying in 1s", errno);
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        int opt = 1;
        setsockopt(listen_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

        struct sockaddr_in server_addr = {
            .sin_family = AF_INET,
            .sin_addr.s_addr = htonl(INADDR_ANY),
            .sin_port = htons(RTSP_PORT),
        };

        if (bind(listen_fd, (struct sockaddr*)&server_addr, sizeof(server_addr)) < 0) {
            ESP_LOGW(TAG, "Bind failed: errno %d, retrying in 1s", errno);
            close(listen_fd);
            listen_fd = -1;
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        if (listen(listen_fd, RTSP_MAX_CLIENTS) < 0) {
            ESP_LOGW(TAG, "Listen failed: errno %d, retrying in 1s", errno);
            close(listen_fd);
            listen_fd = -1;
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
    }

    ESP_LOGI(TAG, "RTSP server listening on port %d (max %d clients)", RTSP_PORT, RTSP_MAX_CLIENTS);

    /* Use a short accept timeout so we can log periodic "waiting" state
     * and detect dead connections. ESP-Hosted remote sockets need this
     * because blocking accept() does not always wake reliably. */
    struct timeval accept_tv = { .tv_sec = 2, .tv_usec = 0 };

    while (1) {
        struct sockaddr_in client_addr;
        socklen_t addr_len = sizeof(client_addr);

        /* Apply timeout before each accept so the loop stays responsive. */
        setsockopt(listen_fd, SOL_SOCKET, SO_RCVTIMEO, &accept_tv, sizeof(accept_tv));

        int client_fd = accept(listen_fd, (struct sockaddr*)&client_addr, &addr_len);
        if (client_fd < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                /* Timeout: no client connected in this 2s window.
                 * Log periodically (every ~10s) so we know the task is alive. */
                static int wait_count = 0;
                if (++wait_count % 5 == 0) {
                    ESP_LOGI(TAG, "Still waiting for client (no connection in %d x 2s)", wait_count);
                }
            } else {
                ESP_LOGW(TAG, "Accept failed: errno %d", errno);
                vTaskDelay(pdMS_TO_TICKS(1000));
            }
            continue;
        }

        ESP_LOGI(TAG, "TCP connection accepted from %d.%d.%d.%d:%d",
                 ((uint8_t*)&client_addr.sin_addr.s_addr)[0],
                 ((uint8_t*)&client_addr.sin_addr.s_addr)[1],
                 ((uint8_t*)&client_addr.sin_addr.s_addr)[2],
                 ((uint8_t*)&client_addr.sin_addr.s_addr)[3],
                 ntohs(client_addr.sin_port));

        rtsp_client_t* c = NULL;
        xSemaphoreTake(s_rtsp.clients_mutex, portMAX_DELAY);
        for (int i = 0; i < RTSP_MAX_CLIENTS; i++) {
            if (!s_rtsp.clients[i].in_use) {
                c = &s_rtsp.clients[i];
                /* Reclaim resources left by the previous connection that used
                 * this slot. The client task cannot free its own stack while
                 * running on it (that caused the bogus stack-overflow crash),
                 * so we free everything here — by now the previous client
                 * task and its rtx_task have both exited (in_use=false was
                 * set, and accept's 2s timeout gives ample time). */
                heap_caps_free(c->stack);
                heap_caps_free(c->tx_stack);
                if (c->tx_mutex) {
                    tx_queue_flush_locked(c);
                    vSemaphoreDelete(c->tx_mutex);
                }
                if (c->tx_ready) {
                    vSemaphoreDelete(c->tx_ready);
                }
                memset(c, 0, sizeof(*c));
                c->rtp.sock_fd = -1;
                c->client_fd = client_fd;
                c->peer = client_addr;
                c->state = RTSP_STATE_INIT;
                c->stream_id = -1;
                c->in_use = true;
                break;
            }
        }
        xSemaphoreGive(s_rtsp.clients_mutex);

        if (!c) {
            ESP_LOGW(TAG, "Max clients (%d) reached, rejecting connection", RTSP_MAX_CLIENTS);
            /* Send a proper RTSP 503 so VLC backs off instead of hammering
             * the port in a reconnect loop. */
            const char* busy =
                "RTSP/1.0 503 Service Unavailable\r\n"
                "CSeq: 0\r\n"
                "Server: xiaozhi-rtsp\r\n\r\n";
            send(client_fd, busy, strlen(busy), 0);
            /* Give the kernel time to flush the response before closing. */
            shutdown(client_fd, SHUT_RDWR);
            vTaskDelay(pdMS_TO_TICKS(50));
            close(client_fd);
            continue;
        }

        /* Client stack MUST be in internal RAM: handle_set_parameter() calls
         * video_rtsp_params_save() -> nvs_commit(), and flash programming
         * disables cache via spi_flash_disable_interrupts_caches_and_other_cpu,
         * which asserts esp_task_stack_is_sane_cache_disabled() if the running
         * task's stack is in PSRAM. Other RTSP task stacks stay in PSRAM. */
        c->stack = heap_caps_malloc(RTSP_CLIENT_STACK_SIZE * sizeof(StackType_t),
                                    MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (!c->stack) {
            ESP_LOGE(TAG, "Client stack alloc failed (internal RAM)");
            xSemaphoreTake(s_rtsp.clients_mutex, portMAX_DELAY);
            c->in_use = false;
            c->client_fd = -1;
            c->rtp.sock_fd = -1;
            xSemaphoreGive(s_rtsp.clients_mutex);
            close(client_fd);
            continue;
        }
        TaskHandle_t client_task =
            xTaskCreateStatic(rtsp_client_task, "rtsp_client", RTSP_CLIENT_STACK_SIZE, c,
                              RTSP_TASK_PRIO, c->stack, &c->tcb);
        if (!client_task) {
            ESP_LOGE(TAG, "Client task create failed");
            xSemaphoreTake(s_rtsp.clients_mutex, portMAX_DELAY);
            c->in_use = false;
            c->client_fd = -1;
            c->rtp.sock_fd = -1;
            heap_caps_free(c->stack);
            c->stack = NULL;
            xSemaphoreGive(s_rtsp.clients_mutex);
            close(client_fd);
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
}

/* ---- Public API --------------------------------------------------------- */

esp_err_t rtsp_server_start(rtsp_playing_changed_cb on_playing_changed,
                            const rtsp_param_handlers_t* param_handlers, void* ctx) {
    memset(&s_rtsp, 0, sizeof(s_rtsp));
    for (int i = 0; i < RTSP_MAX_CLIENTS; i++) {
        s_rtsp.clients[i].rtp.sock_fd = -1;
        s_rtsp.clients[i].client_fd = -1;
        s_rtsp.clients[i].state = RTSP_STATE_INIT;
        s_rtsp.clients[i].stream_id = -1;
    }
    s_playing_clients = 0;
    s_on_playing_changed = on_playing_changed;
    s_param_handlers = param_handlers ? *param_handlers : (rtsp_param_handlers_t){0};
    s_on_playing_ctx = ctx;
    s_listen_task = NULL;

    s_rtsp.clients_mutex = xSemaphoreCreateMutex();
    ESP_RETURN_ON_FALSE(s_rtsp.clients_mutex, ESP_ERR_NO_MEM, TAG, "Mutex create failed");

    ESP_LOGI(TAG,
             "RTSP server state initialized (port %d, max %d clients); "
             "call rtsp_server_listen() after network is up",
             RTSP_PORT, RTSP_MAX_CLIENTS);
    return ESP_OK;
}

esp_err_t rtsp_server_listen(void) {
    if (!s_rtsp.clients_mutex) {
        return ESP_ERR_INVALID_STATE;
    }
    /* Already running? */
    xSemaphoreTake(s_rtsp.clients_mutex, portMAX_DELAY);
    bool already = (s_listen_task != NULL);
    xSemaphoreGive(s_rtsp.clients_mutex);
    if (already) {
        return ESP_OK;
    }

    /* Listen task stack in PSRAM via static allocation. */
    static StaticTask_t listen_tcb;
    StackType_t* listen_stack =
        heap_caps_malloc(RTSP_STACK_SIZE * sizeof(StackType_t), MALLOC_CAP_SPIRAM);
    if (!listen_stack) {
        ESP_LOGE(TAG, "RTSP listen stack alloc failed");
        return ESP_ERR_NO_MEM;
    }
    s_listen_task = xTaskCreateStatic(rtsp_server_task, "rtsp_server", RTSP_STACK_SIZE, NULL,
                                      RTSP_TASK_PRIO, listen_stack, &listen_tcb);
    if (!s_listen_task) {
        s_listen_task = NULL;
        ESP_LOGE(TAG, "RTSP server task create failed");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
