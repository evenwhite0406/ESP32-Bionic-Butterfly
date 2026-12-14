#include <assert.h>
#include <stdio.h>
#include <string.h>

// 使用实际 HTTP / WebSocket 指令处理器，网络传输由测试替身提供。
#include "../main/web_server.c"
#include "freertos/semphr.h"
#include "flight_params.h"

const char web_page_start[] asm("_binary_index_html_start") = "";
const char web_page_end[] asm("_binary_index_html_end") = "";

static char outgoing[1600];
static const char *incoming;
static int incoming_type = HTTPD_WS_TYPE_TEXT;
static uint32_t now_ms = 100;
static int mutex_locked;
static int closed_fd = -1;
static httpd_config_t saved_config;
static httpd_uri_t saved_socket;

SemaphoreHandle_t xSemaphoreCreateMutex(void) { return (void *)1; }
int xSemaphoreTake(SemaphoreHandle_t handle, unsigned delay)
{
    (void)handle; (void)delay;
    assert(!mutex_locked);
    mutex_locked = 1;
    return 1;
}
int xSemaphoreGive(SemaphoreHandle_t handle)
{
    (void)handle;
    assert(mutex_locked);
    mutex_locked = 0;
    return 1;
}
int64_t esp_timer_get_time(void) { return (int64_t)now_ms * 1000; }
const char *wifi_ap_get_ssid(void) { return "Butterfly-FC-test"; }
int httpd_req_to_sockfd(httpd_req_t *req) { return req->fd; }
esp_err_t httpd_resp_set_type(httpd_req_t *req, const char *type) { (void)req; (void)type; return ESP_OK; }
esp_err_t httpd_resp_set_hdr(httpd_req_t *req, const char *name, const char *value) { (void)req; (void)name; (void)value; return ESP_OK; }
esp_err_t httpd_resp_send(httpd_req_t *req, const char *body, int length) { (void)req; (void)body; (void)length; return ESP_OK; }
esp_err_t httpd_ws_recv_frame(httpd_req_t *req, httpd_ws_frame_t *frame, size_t maximum)
{
    (void)req;
    if (!maximum) { frame->type = incoming_type; frame->len = strlen(incoming); return ESP_OK; }
    assert(frame->len <= maximum);
    memcpy(frame->payload, incoming, frame->len);
    return ESP_OK;
}
esp_err_t httpd_ws_send_frame(httpd_req_t *req, httpd_ws_frame_t *frame)
{
    (void)req;
    assert(frame->len < sizeof(outgoing));
    memcpy(outgoing, frame->payload, frame->len);
    outgoing[frame->len] = 0;
    return ESP_OK;
}
esp_err_t httpd_start(httpd_handle_t *handle, const httpd_config_t *config)
{
    *handle = (void *)1;
    saved_config = *config;
    return ESP_OK;
}
esp_err_t httpd_stop(httpd_handle_t handle) { (void)handle; return ESP_OK; }
esp_err_t httpd_register_uri_handler(httpd_handle_t handle, const httpd_uri_t *uri)
{
    (void)handle;
    if (!strcmp(uri->uri, "/ws")) saved_socket = *uri;
    return ESP_OK;
}
int test_close(int fd) { closed_fd = fd; return 0; }

static cJSON *send_command(int fd, const char *command)
{
    incoming = command;
    incoming_type = HTTPD_WS_TYPE_TEXT;
    httpd_req_t request = { .fd = fd };
    assert(socket_handler(&request) == ESP_OK);
    cJSON *reply = cJSON_Parse(outgoing);
    assert(cJSON_IsObject(reply));
    return reply;
}

static void expect_reply(int fd, const char *command, bool accepted, const char *reason)
{
    cJSON *reply = send_command(fd, command);
    assert(cJSON_IsTrue(cJSON_GetObjectItem(reply, "accepted")) == accepted);
    assert(!strcmp(cJSON_GetObjectItem(reply, "reason")->valuestring, reason));
    cJSON_Delete(reply);
}

static void initialize(void)
{
    assert(remote_state_init() == ESP_OK);
    remote_state_publish(8000, true, 0, true, true, false);
    remote_state_publish_flight(true, true, false, false, "DISARMED", "STOP", "NONE");
    assert(web_server_start() == ESP_OK);
    assert(saved_config.close_fn != NULL && saved_socket.is_websocket && saved_socket.handle_ws_control_frames);
    // 回归护栏：状态帧路径的实测最坏栈约 2.7 KB，默认 4096 曾被打穿并触发栈保护重启，
    // 这里钉住 8192，避免以后被改回默认值。
    assert(saved_config.stack_size >= 8192);
}

static void arm(void)
{
    expect_reply(7, "{\"type\":\"arm\",\"seq\":1,\"generation\":1,\"intensity\":0,\"steering\":0}", true, "armed");
}

static void test_protocol_validation(void)
{
    initialize();
    expect_reply(7, "{\"type\":\"control\",\"seq\":1,\"generation\":1,\"intensity\":60,\"steering\":0}", false, "arm_required");
    expect_reply(7, "{\"type\":\"arm\",\"seq\":1,\"intensity\":0,\"steering\":0}", false, "invalid_command");
    expect_reply(7, "{\"type\":\"arm\",\"seq\":1,\"generation\":1,\"intensity\":1,\"steering\":0}", false, "zero_required");
    expect_reply(7, "{\"type\":\"arm\",\"seq\":1,\"generation\":1,\"intensity\":0,\"steering\":0,\"auto_mode\":1}", false, "invalid_command");
    arm();
    expect_reply(7, "{\"type\":\"control\",\"seq\":2,\"generation\":2,\"intensity\":60,\"steering\":-30,\"auto_mode\":true}", true, "controlled");
    expect_reply(7, "{\"type\":\"control\",\"seq\":3,\"generation\":2,\"intensity\":60.1,\"steering\":0}", false, "invalid_command");
    expect_reply(7, "{\"type\":\"control\",\"seq\":3,\"generation\":2,\"intensity\":60,\"steering\":101}", false, "invalid_command");
    remote_snapshot_t state;
    remote_state_snapshot(&state, now_ms);
    assert(state.intensity == 60 && state.steering == -30 && state.auto_mode);
}

static void test_any_socket_stop_and_old_generation(void)
{
    initialize(); arm();
    expect_reply(8, "{\"type\":\"control\",\"seq\":1,\"generation\":2,\"intensity\":60,\"steering\":0}", false, "controller_busy");
    expect_reply(8, "{\"type\":\"stop\"}", true, "stopped");
    assert(remote_state_take_stop_request());
    expect_reply(7, "{\"type\":\"control\",\"seq\":2,\"generation\":2,\"intensity\":60,\"steering\":0}", false, "arm_required");
    expect_reply(7, "{\"type\":\"arm\",\"seq\":3,\"generation\":2,\"intensity\":0,\"steering\":0}", false, "arm_required");
    expect_reply(7, "{\"type\":\"arm\",\"seq\":4,\"generation\":3,\"intensity\":0,\"steering\":0}", true, "armed");
    expect_reply(8, "{\"type\":\"disarm\"}", true, "stopped");
    assert(remote_state_take_stop_request());
}

static void test_close_and_status_owner(void)
{
    initialize(); arm();
    cJSON *reply = send_command(8, "{\"type\":\"status\"}");
    assert(!cJSON_IsTrue(cJSON_GetObjectItem(reply, "is_controller")));
    assert(cJSON_IsTrue(cJSON_GetObjectItem(reply, "control_armed")));
    cJSON_Delete(reply);
    saved_config.close_fn(server, 8);
    assert(closed_fd == 8 && !remote_state_take_stop_request());
    incoming = ""; incoming_type = HTTPD_WS_TYPE_CLOSE;
    httpd_req_t request = { .fd = 7 };
    assert(socket_handler(&request) == ESP_OK);
    assert(remote_state_take_stop_request());
    saved_config.close_fn(server, 7);
    assert(closed_fd == 7);
}

static void test_idle_status_does_not_refresh_control(void)
{
    initialize(); arm();
    now_ms = 500;
    expect_reply(7, "{\"type\":\"status\"}", true, "ok");
    now_ms = 101 + FLIGHT_REMOTE_TIMEOUT_MS;
    expect_reply(7, "{\"type\":\"control\",\"seq\":2,\"generation\":2,\"intensity\":60,\"steering\":0}", false, "arm_required");
    assert(remote_state_take_stop_request());
}

static void test_pitch_protocol_and_diagnostics(void)
{
    initialize();
    expect_reply(7, "{\"type\":\"arm\",\"seq\":1,\"generation\":1,\"intensity\":0,\"steering\":0,\"pitch_percent\":1}", false, "zero_required");
    arm();
    expect_reply(7, "{\"type\":\"control\",\"seq\":2,\"generation\":2,\"intensity\":60,\"steering\":-30,\"pitch_percent\":-100}", true, "controlled");
    remote_snapshot_t state;
    remote_state_snapshot(&state, now_ms);
    assert(state.pitch_percent == -100);
    expect_reply(7, "{\"type\":\"control\",\"seq\":3,\"generation\":2,\"intensity\":60,\"steering\":0,\"pitch_percent\":100.1}", false, "invalid_command");
    expect_reply(7, "{\"type\":\"control\",\"seq\":3,\"generation\":2,\"intensity\":60,\"steering\":0,\"pitch_percent\":true}", false, "invalid_command");
    expect_reply(7, "{\"type\":\"control\",\"seq\":3,\"generation\":2,\"intensity\":60,\"steering\":0,\"pitch_percent\":-101}", false, "invalid_command");
    cJSON *reply = send_command(7, "{\"type\":\"status\"}");
    assert(cJSON_GetObjectItem(reply, "pitch_percent")->valueint == -100);
    cJSON_Delete(reply);
    expect_reply(7, "{\"type\":\"control\",\"seq\":4,\"generation\":2,\"intensity\":60,\"steering\":0}", true, "controlled");
    remote_state_snapshot(&state, now_ms);
    assert(state.pitch_percent == 0);
    remote_state_request_stop_with_reason("测试\"停止\"原因\n第二行");
    remote_state_publish_flight(true, true, false, false, "DISARMED", "STOP", "NONE");
    reply = send_command(7, "{\"type\":\"status\"}");
    assert(!strcmp(cJSON_GetObjectItem(reply, "last_stop_reason")->valuestring, "测试\"停止\"原因\n第二行"));
    assert(cJSON_GetObjectItem(reply, "stop_count")->valueint == 1);
    assert(cJSON_GetObjectItem(reply, "pitch_percent")->valueint == 0);
    cJSON_Delete(reply);
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    if (!strcmp(argv[1], "protocol_validation")) test_protocol_validation();
    else if (!strcmp(argv[1], "any_socket_stop_and_old_generation")) test_any_socket_stop_and_old_generation();
    else if (!strcmp(argv[1], "close_and_status_owner")) test_close_and_status_owner();
    else if (!strcmp(argv[1], "idle_status_does_not_refresh_control")) test_idle_status_does_not_refresh_control();
    else if (!strcmp(argv[1], "pitch_protocol_and_diagnostics")) test_pitch_protocol_and_diagnostics();
    else return 2;
    return 0;
}
