#include "remote_state.h"
#include "flight_params.h"

#include <string.h>
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static SemaphoreHandle_t state_mutex;
static remote_snapshot_t current;
static bool stop_pending;
static uint32_t last_command_ms;

static bool take_state(void)
{
    return state_mutex != NULL && xSemaphoreTake(state_mutex, portMAX_DELAY) == pdTRUE;
}

static uint32_t command_age_locked(uint32_t now_ms)
{
    // 调用者可能在等待互斥锁前采时；期间另一任务已提交更新的一毫秒指令。
    // 有符号差值把这种旧时间视为零龄，避免无符号下溢误判为数十天超时。
    const int32_t elapsed = (int32_t)(now_ms - last_command_ms);
    return elapsed > 0 ? (uint32_t)elapsed : 0U;
}

static void record_command_time_locked(uint32_t now_ms)
{
    // 保持时间戳向前推进，同时允许 uint32_t 毫秒计数正常回绕。
    if (current.command_count == 0 || (int32_t)(now_ms - last_command_ms) >= 0) {
        last_command_ms = now_ms;
    }
}

static void stop_locked(const char *reason)
{
    // 同一个已锁定事件只记录一次；后续保护轮询或套接字关闭不能覆盖原始原因。
    if (current.stop_latched && !current.control_armed) {
        return;
    }
    current.stop_latched = true;
    current.control_armed = false;
    current.controller_fd = -1;
    current.intensity = 0;
    current.steering = 0;
    current.pitch_percent = 0;
    current.stop_count++;
    snprintf(current.last_stop_reason, sizeof(current.last_stop_reason), "%s",
             reason && reason[0] ? reason : "停止输出");
    current.generation++;
    stop_pending = true;
}

static void expire_locked(uint32_t now_ms)
{
    if (current.control_armed
        && command_age_locked(now_ms) > FLIGHT_REMOTE_TIMEOUT_MS) {
        stop_locked("遥控心跳超时");
    }
}

esp_err_t remote_state_init(void)
{
    if (state_mutex != NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    memset(&current, 0, sizeof(current));
    current.controller_fd = -1;
    current.generation = 1;
    strcpy(current.flight_state, "DISARMED");
    strcpy(current.flight_mode, "STOP");
    strcpy(current.flight_fault, "NONE");
    state_mutex = xSemaphoreCreateMutex();
    return state_mutex != NULL ? ESP_OK : ESP_ERR_NO_MEM;
}

void remote_state_publish(int battery_mv, bool battery_valid, uint32_t battery_age_ms,
                          bool imu_healthy, bool imu_calibrated, bool bench_active)
{
    if (take_state()) {
        current.battery_mv = battery_mv;
        current.battery_valid = battery_valid;
        current.battery_age_ms = battery_age_ms;
        current.imu_healthy = imu_healthy;
        current.imu_calibrated = imu_calibrated;
        current.bench_active = bench_active;
        xSemaphoreGive(state_mutex);
    }
}

esp_err_t remote_state_accept_control(int intensity, int steering, uint32_t now_ms)
{
    if (intensity < 0 || intensity > 100 || steering < -100 || steering > 100) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!take_state()) {
        return ESP_FAIL;
    }
    esp_err_t result = ESP_OK;
    if (current.flight_enabled || current.stop_latched) {
        result = ESP_ERR_INVALID_STATE;
    } else {
        // 兼容旧指令通路验证；正式飞行禁止绕过会话与代际校验。
        current.intensity = (uint8_t)intensity;
        current.steering = (int8_t)steering;
        record_command_time_locked(now_ms);
        current.command_count++;
    }
    xSemaphoreGive(state_mutex);
    return result;
}

void remote_state_request_stop(void)
{
    remote_state_request_stop_with_reason("网页停止指令");
}

void remote_state_request_stop_with_reason(const char *reason)
{
    if (take_state()) {
        stop_locked(reason);
        xSemaphoreGive(state_mutex);
    }
}

bool remote_state_take_stop_request(void)
{
    bool requested = false;
    if (take_state()) {
        requested = stop_pending;
        stop_pending = false;
        xSemaphoreGive(state_mutex);
    }
    return requested;
}

void remote_state_expire_command(uint32_t now_ms)
{
    if (take_state()) {
        expire_locked(now_ms);
        if (!current.flight_enabled && current.command_count > 0
            && command_age_locked(now_ms) > FLIGHT_REMOTE_TIMEOUT_MS) {
            // 兼容旧指令回显模式；正式飞行超时已撤销授权并请求停止。
            current.intensity = 0;
            current.steering = 0;
            current.pitch_percent = 0;
        }
        xSemaphoreGive(state_mutex);
    }
}

void remote_state_snapshot(remote_snapshot_t *snapshot, uint32_t now_ms)
{
    if (snapshot == NULL) {
        return;
    }
    if (take_state()) {
        *snapshot = current;
        snapshot->command_age_ms = current.command_count > 0
                                   ? command_age_locked(now_ms) : UINT32_MAX;
        snapshot->command_fresh = snapshot->command_count > 0
                                  && snapshot->command_age_ms <= FLIGHT_REMOTE_TIMEOUT_MS;
        xSemaphoreGive(state_mutex);
    } else {
        memset(snapshot, 0, sizeof(*snapshot));
    }
}

esp_err_t remote_state_accept_arm(int fd, uint32_t generation, int intensity,
                                  int steering, bool auto_mode, uint32_t now_ms)
{
    return remote_state_accept_arm_axes(fd, generation, intensity, steering, 0, auto_mode, now_ms);
}

esp_err_t remote_state_accept_arm_axes(int fd, uint32_t generation, int intensity,
                                      int steering, int pitch_percent, bool auto_mode,
                                      uint32_t now_ms)
{
    if (fd < 0 || intensity != 0 || steering != 0 || pitch_percent != 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!take_state()) {
        return ESP_FAIL;
    }
    expire_locked(now_ms);
    esp_err_t result = ESP_ERR_INVALID_STATE;
    if (current.flight_enabled && current.flight_ready && !stop_pending
        && !current.control_armed && generation == current.generation) {
        current.controller_fd = fd;
        current.control_armed = true;
        current.stop_latched = false;
        current.auto_mode = auto_mode;
        current.intensity = 0;
        current.steering = 0;
        current.pitch_percent = 0;
        current.generation++;
        record_command_time_locked(now_ms);
        current.command_count++;
        result = ESP_OK;
    }
    xSemaphoreGive(state_mutex);
    return result;
}

esp_err_t remote_state_accept_control_from(int fd, uint32_t generation, int intensity,
                                           int steering, bool auto_mode, uint32_t now_ms)
{
    return remote_state_accept_control_axes_from(fd, generation, intensity, steering,
                                                 0, auto_mode, now_ms);
}

esp_err_t remote_state_accept_control_axes_from(int fd, uint32_t generation, int intensity,
                                               int steering, int pitch_percent,
                                               bool auto_mode, uint32_t now_ms)
{
    if (fd < 0 || intensity < 0 || intensity > 100 || steering < -100 || steering > 100
        || pitch_percent < -100 || pitch_percent > 100) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!take_state()) {
        return ESP_FAIL;
    }
    expire_locked(now_ms);
    esp_err_t result = ESP_ERR_INVALID_STATE;
    if (current.flight_enabled && current.control_armed && !current.stop_latched
        && current.controller_fd == fd && current.generation == generation) {
        current.intensity = (uint8_t)intensity;
        current.steering = (int8_t)steering;
        current.pitch_percent = (int8_t)pitch_percent;
        current.auto_mode = auto_mode;
        record_command_time_locked(now_ms);
        current.command_count++;
        result = ESP_OK;
    }
    xSemaphoreGive(state_mutex);
    return result;
}

void remote_state_disconnect_controller(int fd)
{
    if (take_state()) {
        // 非控制会话（例如页面下载连接）关闭不会打断当前控制端。
        if (fd == current.controller_fd) {
            stop_locked("控制网页已断开");
        }
        xSemaphoreGive(state_mutex);
    }
}

void remote_state_disconnect_all(void)
{
    remote_state_request_stop_with_reason("Wi-Fi 连接已断开");
}

void remote_state_publish_flight(bool enabled, bool ready, bool armed, bool active,
                                 const char *state, const char *mode, const char *fault)
{
    if (take_state()) {
        current.flight_enabled = enabled;
        current.flight_ready = ready;
        current.flight_armed = armed;
        current.flight_active = active;
        if ((!enabled || !ready) && current.control_armed) {
            // 主循环公布物理条件失效时立即撤销网页授权，旧控制包不能继续刷新心跳。
            stop_locked(fault && strcmp(fault, "NONE") != 0 ? fault : "飞控条件未就绪");
        }
        snprintf(current.flight_state, sizeof(current.flight_state), "%s", state ? state : "UNKNOWN");
        snprintf(current.flight_mode, sizeof(current.flight_mode), "%s", mode ? mode : "STOP");
        snprintf(current.flight_fault, sizeof(current.flight_fault), "%s", fault ? fault : "NONE");
        xSemaphoreGive(state_mutex);
    }
}

bool remote_state_begin_output(uint32_t generation, uint32_t now_ms)
{
    if (!take_state()) {
        return false;
    }
    expire_locked(now_ms);
    if (current.flight_enabled && current.control_armed && !current.stop_latched
        && current.generation == generation) {
        return true;
    }
    xSemaphoreGive(state_mutex);
    return false;
}

void remote_state_end_output(void)
{
    xSemaphoreGive(state_mutex);
}
