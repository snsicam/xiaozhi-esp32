/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * HTTP endpoints:
 *   GET    /status                         firmware/partition/OTA/SD status (JSON)
 *   GET/POST /provision                    enable C5 BT and start BLE WiFi provisioning
 *   GET    /ota?url=<firmware-url>         trigger OTA
 *   POST   /ota  (body = firmware URL)     trigger OTA
 *   GET    /sd/info                        card capacity & free space (JSON)
 *   GET    /sd/ls?path=/sdcard[/dir]       directory listing (JSON)
 *   GET    /sd/read?path=/sdcard/<file>    read file (raw)
 *   POST   /sd/write?path=/sdcard/<file>[&append=1]  write request body to file
 *   DELETE /sd/delete?path=/sdcard/<file>  remove file
 *
 * Paths must stay under CONFIG_SD_CARD_MOUNT_POINT.
 */

#include <ctype.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/param.h>
#include <sys/unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_check.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"
#include "ota_manager.h"
#include "sd_manager.h"
#include "http_control.h"
#if CONFIG_BLE_PROVISION_ENABLE
#include "wifi_prov.h"
#endif

static const char *TAG = "http_control";

#define HTTP_MAX_HEADER     4096
#define HTTP_MAX_BODY       (256 * 1024)
#define HTTP_MAX_FILE       (128 * 1024)
#define HTTP_BACKLOG        4

static int hex_val(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static void url_decode(const char *src, size_t src_len, char *dst, size_t dst_size)
{
    size_t j = 0;
    for (size_t i = 0; i < src_len && j + 1 < dst_size; ) {
        int hi = 0;
        int lo = 0;
        if (src[i] == '%' && i + 2 < src_len &&
            (hi = hex_val(src[i + 1])) >= 0 && (lo = hex_val(src[i + 2])) >= 0) {
            dst[j++] = (char)((hi << 4) | lo);
            i += 3;
        } else if (src[i] == '+') {
            dst[j++] = ' ';
            i++;
        } else {
            dst[j++] = src[i++];
        }
    }
    dst[j] = '\0';
}

static bool query_get(const char *query, const char *key, char *out, size_t out_size)
{
    if (query == NULL || key == NULL) {
        return false;
    }
    size_t key_len = strlen(key);
    const char *p = query;
    while (*p != '\0') {
        const char *end = strchr(p, '&');
        size_t seg_len = end ? (size_t)(end - p) : strlen(p);
        if (seg_len > key_len && strncmp(p, key, key_len) == 0 && p[key_len] == '=') {
            url_decode(p + key_len + 1, seg_len - key_len - 1, out, out_size);
            return true;
        }
        if (end == NULL) {
            break;
        }
        p = end + 1;
    }
    return false;
}

static bool safe_sd_path(const char *path)
{
    if (path == NULL) {
        return false;
    }
    const char *prefix = SD_MOUNT_POINT "/";
    size_t prefix_len = strlen(prefix);
    if (strncmp(path, prefix, prefix_len) != 0) {
        return false;
    }
    /* Reject any ".." component */
    const char *p = path + prefix_len;
    while (*p != '\0') {
        if (p[0] == '.' && p[1] == '.' && (p[2] == '/' || p[2] == '\0')) {
            return false;
        }
        p++;
    }
    return true;
}

static void send_all(int sock, const void *buf, size_t len)
{
    const char *p = buf;
    while (len > 0) {
        int n = send(sock, p, len, 0);
        if (n <= 0) {
            return;
        }
        p += n;
        len -= (size_t)n;
    }
}

static void send_response(int sock, int code, const char *reason,
                          const char *content_type, const void *body, size_t body_len)
{
    char header[256];
    int n = snprintf(header, sizeof(header),
                     "HTTP/1.1 %d %s\r\n"
                     "Content-Type: %s\r\n"
                     "Content-Length: %zu\r\n"
                     "Connection: close\r\n\r\n",
                     code, reason, content_type, body_len);
    send_all(sock, header, (size_t)n);
    if (body != NULL && body_len > 0) {
        send_all(sock, body, body_len);
    }
}

static void send_text(int sock, int code, const char *reason, const char *text)
{
    send_response(sock, code, reason, "text/plain; charset=utf-8", text, strlen(text));
}

static void send_json(int sock, int code, const char *reason, const char *json)
{
    send_response(sock, code, reason, "application/json", json, strlen(json));
}

static bool recv_line(int sock, char *buf, size_t size)
{
    size_t len = 0;
    while (len + 1 < size) {
        char c;
        int n = recv(sock, &c, 1, 0);
        if (n <= 0) {
            return false;
        }
        if (c == '\r') {
            continue;
        }
        if (c == '\n') {
            buf[len] = '\0';
            return true;
        }
        buf[len++] = c;
    }
    buf[len] = '\0';
    return false;
}

static bool recv_body(int sock, size_t len, char *buf)
{
    size_t got = 0;
    while (got < len) {
        int n = recv(sock, buf + got, len - got, 0);
        if (n <= 0) {
            return false;
        }
        got += (size_t)n;
    }
    buf[len] = '\0';
    return true;
}

static void __attribute__((noinline)) send_status_json(int sock)
{
    ota_status_t st;
    ota_manager_get_status(&st);
    uint64_t total = 0, free_bytes = 0;
    bool sd_ok = sd_manager_is_mounted() &&
                 sd_manager_info(&total, &free_bytes) == ESP_OK;
    char json[512];
    snprintf(json, sizeof(json),
             "{\"version\":\"%s\",\"partition\":\"%s\",\"ota_state\":%d,"
             "\"ota_busy\":%s,\"ota_error\":\"%s\","
             "\"sd_mounted\":%s,\"sd_total\":%llu,\"sd_free\":%llu}",
             st.version, st.partition, (int)st.state,
             ota_manager_is_busy() ? "true" : "false", st.last_error,
             sd_ok ? "true" : "false",
             (unsigned long long)total, (unsigned long long)free_bytes);
    send_json(sock, 200, "OK", json);
}

static void __attribute__((noinline)) handle_request(int sock, const char *method,
                                                     const char *target, const char *body,
                                                     size_t body_len)
{
    char path[512];

    const char *q = strchr(target, '?');
    size_t path_len = q ? (size_t)(q - target) : strlen(target);
    if (path_len >= sizeof(path)) {
        send_text(sock, 414, "URI Too Long", "URI too long\n");
        return;
    }
    url_decode(target, path_len, path, sizeof(path));
    const char *query = (q != NULL) ? q + 1 : "";

    if (strcmp(path, "/status") == 0 && strcmp(method, "GET") == 0) {
        send_status_json(sock);
        return;
    }

#if CONFIG_BLE_PROVISION_ENABLE
    if (strcmp(path, "/provision") == 0 &&
        (strcmp(method, "GET") == 0 || strcmp(method, "POST") == 0)) {
        esp_err_t err = wifi_prov_request();
        if (err == ESP_OK) {
            send_json(sock, 200, "OK",
                      "{\"status\":\"provisioning\",\"ble_controller\":\"on\"}");
        } else {
            char json[160];
            snprintf(json, sizeof(json), "{\"status\":\"error\",\"err\":\"%s\"}",
                     esp_err_to_name(err));
            send_json(sock, 500, "Internal Server Error", json);
        }
        return;
    }
#endif

    if (strcmp(path, "/ota") == 0 &&
        (strcmp(method, "GET") == 0 || strcmp(method, "POST") == 0)) {
        char url[512] = { 0 };
        if (strcmp(method, "GET") == 0) {
            query_get(query, "url", url, sizeof(url));
        } else if (body_len > 0 && body_len < sizeof(url)) {
            memcpy(url, body, body_len);
            url[body_len] = '\0';
        }
        if (url[0] == '\0' && CONFIG_FW_OTA_URL[0] != '\0') {
            snprintf(url, sizeof(url), "%s", CONFIG_FW_OTA_URL);
        }
        if (url[0] == '\0' ||
            (strncmp(url, "http://", 7) != 0 && strncmp(url, "https://", 8) != 0)) {
            send_text(sock, 400, "Bad Request",
                      "Missing or unsupported OTA URL (http:// or https:// required)\n");
            return;
        }
        esp_err_t ret = ota_manager_trigger_async(url, NULL);
        if (ret != ESP_OK) {
            send_text(sock, 503, "Service Unavailable", "OTA trigger failed\n");
            return;
        }
        send_text(sock, 202, "Accepted", "OTA started\n");
        return;
    }

    if (strcmp(path, "/sd/info") == 0 && strcmp(method, "GET") == 0) {
        uint64_t total = 0, free_bytes = 0;
        if (sd_manager_info(&total, &free_bytes) != ESP_OK) {
            send_text(sock, 503, "Service Unavailable", "SD card not mounted\n");
            return;
        }
        char json[160];
        snprintf(json, sizeof(json), "{\"total\":%llu,\"free\":%llu}",
                 (unsigned long long)total, (unsigned long long)free_bytes);
        send_json(sock, 200, "OK", json);
        return;
    }

    if (strcmp(path, "/sd/ls") == 0 && strcmp(method, "GET") == 0) {
        char dir[512];
        if (!query_get(query, "path", dir, sizeof(dir))) {
            snprintf(dir, sizeof(dir), "%s", SD_MOUNT_POINT);
        }
        if (strncmp(dir, SD_MOUNT_POINT, strlen(SD_MOUNT_POINT)) != 0 || !safe_sd_path(dir)) {
            /* Allow the bare mount point too */
            if (strcmp(dir, SD_MOUNT_POINT) != 0) {
                send_text(sock, 403, "Forbidden", "Invalid SD path\n");
                return;
            }
        }
        char *json = malloc(8192);
        if (json == NULL) {
            send_text(sock, 500, "Internal Server Error", "Out of memory\n");
            return;
        }
        if (sd_manager_list_json(dir, json, 8192) != ESP_OK) {
            free(json);
            send_text(sock, 404, "Not Found", "Directory not found or SD unmounted\n");
            return;
        }
        send_json(sock, 200, "OK", json);
        free(json);
        return;
    }

    if (strcmp(path, "/sd/read") == 0 && strcmp(method, "GET") == 0) {
        char file[512];
        if (!query_get(query, "path", file, sizeof(file)) || !safe_sd_path(file)) {
            send_text(sock, 400, "Bad Request", "Invalid SD file path\n");
            return;
        }
        char *buf = malloc(HTTP_MAX_FILE);
        if (buf == NULL) {
            send_text(sock, 500, "Internal Server Error", "Out of memory\n");
            return;
        }
        size_t len = 0;
        esp_err_t ret = sd_manager_read_file(file, buf, HTTP_MAX_FILE - 1, &len);
        if (ret != ESP_OK) {
            free(buf);
            send_text(sock, 404, "Not Found", "File not found or SD unmounted\n");
            return;
        }
        buf[len] = '\0';
        send_response(sock, 200, "OK", "application/octet-stream", buf, len);
        free(buf);
        return;
    }

    if (strcmp(path, "/sd/write") == 0 && strcmp(method, "POST") == 0) {
        char file[512];
        if (!query_get(query, "path", file, sizeof(file)) || !safe_sd_path(file)) {
            send_text(sock, 400, "Bad Request", "Invalid SD file path\n");
            return;
        }
        char append_str[16];
        bool append = query_get(query, "append", append_str, sizeof(append_str)) &&
                      strcmp(append_str, "1") == 0;
        if (sd_manager_write_file(file, body, body_len, append) != ESP_OK) {
            send_text(sock, 500, "Internal Server Error", "SD write failed\n");
            return;
        }
        char msg[64];
        snprintf(msg, sizeof(msg), "Wrote %zu bytes\n", body_len);
        send_text(sock, 200, "OK", msg);
        return;
    }

    if (strcmp(path, "/sd/delete") == 0 && strcmp(method, "DELETE") == 0) {
        char file[512];
        if (!query_get(query, "path", file, sizeof(file)) || !safe_sd_path(file)) {
            send_text(sock, 400, "Bad Request", "Invalid SD file path\n");
            return;
        }
        if (unlink(file) != 0) {
            send_text(sock, 404, "Not Found", "Delete failed\n");
            return;
        }
        send_text(sock, 200, "OK", "Deleted\n");
        return;
    }

    send_text(sock, 404, "Not Found", "Unknown endpoint\n");
}

static void handle_client(int sock)
{
    struct timeval tv = { .tv_sec = 5, .tv_usec = 0 };
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    char *header = malloc(HTTP_MAX_HEADER);
    char *body = malloc(HTTP_MAX_BODY + 1);
    if (header == NULL || body == NULL) {
        ESP_LOGE(TAG, "Out of memory handling request");
        free(header);
        free(body);
        close(sock);
        return;
    }

    if (!recv_line(sock, header, HTTP_MAX_HEADER)) {
        goto cleanup;
    }
    char method[16], target[512], version[16];
    if (sscanf(header, "%15s %511s %15s", method, target, version) != 3) {
        send_text(sock, 400, "Bad Request", "Malformed request line\n");
        goto cleanup;
    }

    size_t content_length = 0;
    char line[256];
    while (recv_line(sock, line, sizeof(line)) && line[0] != '\0') {
        if (strncasecmp(line, "Content-Length:", 15) == 0) {
            content_length = (size_t)strtoul(line + 15, NULL, 10);
        }
    }
    if (content_length > HTTP_MAX_BODY) {
        send_text(sock, 413, "Payload Too Large", "Body too large\n");
        goto cleanup;
    }
    size_t body_len = 0;
    if (content_length > 0) {
        if (!recv_body(sock, content_length, body)) {
            goto cleanup;
        }
        body_len = content_length;
    }

    handle_request(sock, method, target, body, body_len);

cleanup:
    free(header);
    free(body);
    close(sock);
}

static void http_server_task(void *arg)
{
    int listen_fd = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (listen_fd < 0) {
        ESP_LOGE(TAG, "socket failed: errno=%d", errno);
        vTaskDelete(NULL);
        return;
    }
    int opt = 1;
    setsockopt(listen_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in addr = {
        .sin_family = AF_INET,
        .sin_port = htons(CONFIG_HTTP_CONTROL_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(listen_fd, (struct sockaddr *)&addr, sizeof(addr)) < 0 ||
        listen(listen_fd, HTTP_BACKLOG) < 0) {
        ESP_LOGE(TAG, "bind/listen failed on port %d: errno=%d",
                 CONFIG_HTTP_CONTROL_PORT, errno);
        close(listen_fd);
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG, "HTTP control listening on port %d", CONFIG_HTTP_CONTROL_PORT);

    while (true) {
        int client_fd = accept(listen_fd, NULL, NULL);
        if (client_fd < 0) {
            ESP_LOGW(TAG, "accept failed: errno=%d", errno);
            continue;
        }
        handle_client(client_fd);
    }
}

esp_err_t http_control_start(void)
{
    if (xTaskCreate(http_server_task, "http_ctrl", 8192, NULL, 5, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}
