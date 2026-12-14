#include "web_server.h"

#include <limits.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "cJSON.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "remote_state.h"
#include "wifi_ap.h"

#define MAX_COMMAND_BYTES 192U

static const char *TAG = "web_server";
static httpd_handle_t server;

extern const char web_page_start[] asm("_binary_index_html_start");
extern const char web_page_end[] asm("_binary_index_html_end");

static uint32_t monotonic_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static esp_err_t page_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, web_page_start, web_page_end - web_page_start - 1);
}

// 将诊断字符串安全转义为 JSON 字符串字面量（零堆分配，避免高频状态帧产生内存碎片）。
static bool format_json_string(char *dst, size_t dst_size, const char *src)
{
    if (dst == NULL || dst_size < 3U) {
        return false;
    }
    const unsigned char *in = (const unsigned char *)(src ? src : "");
    size_t pos = 0;
    dst[pos++] = '"';
    for (; *in != '\0'; ++in) {
        const unsigned char c = *in;
        if (c == '"' || c == '\\' || c == '\b' || c == '\f'
            || c == '\n' || c == '\r' || c == '\t') {
            if (pos + 2U >= dst_size) {
                return false;
            }
            dst[pos++] = '\\';
            dst[pos++] = c == '"' ? '"' : c == '\\' ? '\\' : c == '\b' ? 'b'
                       : c == '\f' ? 'f' : c == '\n' ? 'n' : c == '\r' ? 'r' : 't';
        } else if (c < 0x20U) {
            if (pos + 6U >= dst_size) {
                return false;
            }
            int written = snprintf(dst + pos, dst_size - pos, "\\u%04x", (unsigned)c);
            if (written != 6) {
                return false;
            }
            pos += 6U;
        } else {
            if (pos + 1U >= dst_size) {
                return false;
            }
            dst[pos++] = (char)c;
        }
    }
    if (pos + 2U > dst_size) {
        return false;
    }
    dst[pos++] = '"';
    dst[pos] = '\0';
    return true;
}

static esp_err_t send_status(httpd_req_t *req, bool accepted, const char *reason,
                             int sequence)
{
    remote_snapshot_t status;
    remote_state_snapshot(&status, monotonic_ms());
    // 状态帧与转义缓冲放静态区，单线程 httpd 串行执行无并发写入，既省栈又零堆分配。
    static char fault_json[384];
    static char stop_json[384];
    if (!format_json_string(fault_json, sizeof(fault_json), status.flight_fault)
        || !format_json_string(stop_json, sizeof(stop_json), status.last_stop_reason)) {
        return ESP_ERR_INVALID_SIZE;
    }
    static char body[1536];
    int length = snprintf(body, sizeof(body),
                          "{\"type\":\"status\",\"accepted\":%s,\"reason\":\"%s\","
                          "\"seq\":%d,\"ssid\":\"%s\",\"battery_mv\":%d,"
                          "\"battery_valid\":%s,\"battery_age_ms\":%lu,"
                          "\"imu_healthy\":%s,\"imu_calibrated\":%s,"
                          "\"bench_active\":%s,\"stop_latched\":%s,"
                          "\"intensity\":%u,\"steering\":%d,\"pitch_percent\":%d,"
                          "\"command_count\":%lu,\"command_age_ms\":%lu,"
                          "\"command_fresh\":%s,"
                          "\"generation\":%lu,\"control_armed\":%s,"
                          "\"is_controller\":%s,\"auto_mode\":%s,"
                          "\"actuation_enabled\":%s,\"flight_ready\":%s,"
                          "\"flight_armed\":%s,\"flight_active\":%s,"
                          "\"flight_state\":\"%s\",\"flight_mode\":\"%s\","
                          "\"flight_fault\":%s,\"last_stop_reason\":%s,\"stop_count\":%lu}",
                          accepted ? "true" : "false", reason, sequence,
                          wifi_ap_get_ssid(), status.battery_mv,
                          status.battery_valid ? "true" : "false",
                          (unsigned long)status.battery_age_ms,
                          status.imu_healthy ? "true" : "false",
                          status.imu_calibrated ? "true" : "false",
                          status.bench_active ? "true" : "false",
                          status.stop_latched ? "true" : "false",
                          status.intensity, status.steering, status.pitch_percent,
                          (unsigned long)status.command_count,
                          (unsigned long)status.command_age_ms,
                          status.command_fresh ? "true" : "false",
                          (unsigned long)status.generation,
                          status.control_armed ? "true" : "false",
                          status.controller_fd == httpd_req_to_sockfd(req) ? "true" : "false",
                          status.auto_mode ? "true" : "false",
                          status.flight_enabled ? "true" : "false",
                          status.flight_ready ? "true" : "false",
                          status.flight_armed ? "true" : "false",
                          status.flight_active ? "true" : "false",
                          status.flight_state, status.flight_mode, fault_json, stop_json,
                          (unsigned long)status.stop_count);
    if (length < 0 || length >= (int)sizeof(body)) {
        return ESP_ERR_INVALID_SIZE;
    }
    httpd_ws_frame_t frame = {
        .type = HTTPD_WS_TYPE_TEXT,
        .payload = (uint8_t *)body,
        .len = (size_t)length,
    };
    return httpd_ws_send_frame(req, &frame);
}

static bool json_integer_in_range(const cJSON *item, int minimum, int maximum)
{
    return cJSON_IsNumber(item) && item->valuedouble >= minimum
           && item->valuedouble <= maximum
           && item->valuedouble == (double)item->valueint;
}

static bool json_generation(const cJSON *item)
{
    return cJSON_IsNumber(item) && item->valuedouble >= 0
           && item->valuedouble <= UINT32_MAX
           && item->valuedouble == (double)(uint32_t)item->valuedouble;
}

static void socket_closed(httpd_handle_t handle, int fd)
{
    (void)handle;
    remote_state_disconnect_controller(fd);
    // 自定义关闭回调后，HTTP 服务不会再替调用者关闭套接字。
    close(fd);
}

static esp_err_t socket_handler(httpd_req_t *req)
{
    httpd_ws_frame_t frame = {0};
    esp_err_t err = httpd_ws_recv_frame(req, &frame, 0);
    if (err != ESP_OK) {
        return err;
    }
    if (frame.len > MAX_COMMAND_BYTES) {
        return ESP_FAIL;
    }
    char command[MAX_COMMAND_BYTES + 1];
    frame.payload = (uint8_t *)command;
    err = httpd_ws_recv_frame(req, &frame, MAX_COMMAND_BYTES);
    if (err != ESP_OK) {
        return err;
    }
    command[frame.len] = '\0';

    if (frame.type == HTTPD_WS_TYPE_CLOSE) {
        remote_state_disconnect_controller(httpd_req_to_sockfd(req));
        return httpd_ws_send_frame(req, &frame);
    }
    if (frame.type == HTTPD_WS_TYPE_PING) {
        frame.type = HTTPD_WS_TYPE_PONG;
        return httpd_ws_send_frame(req, &frame);
    }
    if (frame.type == HTTPD_WS_TYPE_PONG) {
        return ESP_OK;
    }
    if (frame.type != HTTPD_WS_TYPE_TEXT || frame.len == 0) {
        return send_status(req, false, "invalid_frame", -1);
    }

    cJSON *root = cJSON_ParseWithLength(command, frame.len);
    if (!cJSON_IsObject(root)) {
        cJSON_Delete(root);
        return send_status(req, false, "invalid_json", -1);
    }

    const cJSON *type = cJSON_GetObjectItemCaseSensitive(root, "type");
    const cJSON *seq = cJSON_GetObjectItemCaseSensitive(root, "seq");
    int sequence = json_integer_in_range(seq, 0, INT_MAX) ? seq->valueint : -1;
    int fd = httpd_req_to_sockfd(req);
    uint32_t now_ms = monotonic_ms();
    bool accepted = false;
    const char *reason = "invalid_command";

    if (cJSON_IsString(type) && strcmp(type->valuestring, "status") == 0) {
        accepted = true;
        reason = "ok";
    } else if (cJSON_IsString(type)
               && (strcmp(type->valuestring, "stop") == 0
                   || strcmp(type->valuestring, "disarm") == 0)) {
        // 停止命令不受控制端租约限制，任何已连入热点的页面都能触发。
        remote_state_request_stop();
        accepted = true;
        reason = "stopped";
        ESP_LOGW(TAG, "收到网页停止输出指令");
    } else if (cJSON_IsString(type) && sequence >= 0
               && (strcmp(type->valuestring, "control") == 0
                   || strcmp(type->valuestring, "arm") == 0)) {
        const cJSON *intensity = cJSON_GetObjectItemCaseSensitive(root, "intensity");
        const cJSON *steering = cJSON_GetObjectItemCaseSensitive(root, "steering");
        const cJSON *pitch = cJSON_GetObjectItemCaseSensitive(root, "pitch_percent");
        const cJSON *generation = cJSON_GetObjectItemCaseSensitive(root, "generation");
        const cJSON *auto_mode = cJSON_GetObjectItemCaseSensitive(root, "auto_mode");
        if (json_integer_in_range(intensity, 0, 100)
            && json_integer_in_range(steering, -100, 100)
            && (pitch == NULL || json_integer_in_range(pitch, -100, 100))
            && json_generation(generation) && (auto_mode == NULL || cJSON_IsBool(auto_mode))) {
            remote_snapshot_t state;
            remote_state_snapshot(&state, now_ms);
            const bool assisted = auto_mode != NULL ? cJSON_IsTrue(auto_mode) : state.auto_mode;
            const int pitch_percent = pitch != NULL ? pitch->valueint : 0;
            if (!state.flight_enabled) {
                reason = "bench_mode";
            } else if (state.control_armed && state.controller_fd != fd) {
                reason = "controller_busy";
            } else if (strcmp(type->valuestring, "arm") == 0) {
                err = remote_state_accept_arm_axes(fd, (uint32_t)generation->valuedouble,
                                              intensity->valueint, steering->valueint,
                                              pitch_percent, assisted, now_ms);
                accepted = err == ESP_OK;
                reason = accepted ? "armed"
                         : intensity->valueint != 0 || steering->valueint != 0 || pitch_percent != 0 ? "zero_required"
                         : !state.flight_ready ? "not_ready" : "arm_required";
            } else {
                err = remote_state_accept_control_axes_from(fd, (uint32_t)generation->valuedouble,
                                                       intensity->valueint, steering->valueint,
                                                       pitch_percent, assisted, now_ms);
                accepted = err == ESP_OK;
                reason = accepted ? "controlled" : "arm_required";
            }
        }
    }

    cJSON_Delete(root);
    return send_status(req, accepted, reason, sequence);
}

esp_err_t web_server_start(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    // 默认 4096 字节栈放不下状态帧这条路径：修复前 send_status 自身帧 2144 字节，
    // 其内 snprintf 再进 newlib 完整版 _svfprintf_r 1152 字节，前面还有
    // socket_handler 656 字节与 httpd 内部调用链。实机表现为手机一连上热点、
    // 网页 WebSocket 刚建立就触发栈保护重启。
    // 这里放宽到 8192 字节；2026-10-05 实机测得该任务最大用量约 2984 字节。
    config.stack_size = 8192;
    config.max_uri_handlers = 2;
    config.max_open_sockets = 4;
    config.close_fn = socket_closed;
    esp_err_t err = httpd_start(&server, &config);
    if (err != ESP_OK) {
        return err;
    }

    const httpd_uri_t page = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = page_handler,
    };
    const httpd_uri_t socket = {
        .uri = "/ws",
        .method = HTTP_GET,
        .handler = socket_handler,
        .is_websocket = true,
        .handle_ws_control_frames = true,
    };
    err = httpd_register_uri_handler(server, &page);
    if (err == ESP_OK) {
        err = httpd_register_uri_handler(server, &socket);
    }
    if (err != ESP_OK) {
        httpd_stop(server);
        server = NULL;
        return err;
    }
    ESP_LOGI(TAG, "手机网页服务已启动");
    return ESP_OK;
}
