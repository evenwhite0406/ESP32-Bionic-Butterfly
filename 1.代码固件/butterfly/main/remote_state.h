#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

typedef struct {
    int battery_mv;
    bool battery_valid;
    uint32_t battery_age_ms;
    bool imu_healthy;
    bool imu_calibrated;
    bool bench_active;
    bool stop_latched;
    uint8_t intensity;
    int8_t steering;
    int8_t pitch_percent;
    uint32_t command_count;
    uint32_t command_age_ms;
    bool command_fresh;
    uint32_t generation;
    int controller_fd;
    bool control_armed;
    bool auto_mode;
    bool flight_enabled;
    bool flight_ready;
    bool flight_armed;
    bool flight_active;
    char flight_state[24];
    char flight_mode[24];
    char flight_fault[128];
    char last_stop_reason[128];
    uint32_t stop_count;
} remote_snapshot_t;

esp_err_t remote_state_init(void);
void remote_state_publish(int battery_mv, bool battery_valid, uint32_t battery_age_ms,
                          bool imu_healthy, bool imu_calibrated, bool bench_active);
esp_err_t remote_state_accept_control(int intensity, int steering, uint32_t now_ms);
void remote_state_request_stop(void);
void remote_state_request_stop_with_reason(const char *reason);
bool remote_state_take_stop_request(void);
void remote_state_expire_command(uint32_t now_ms);
void remote_state_snapshot(remote_snapshot_t *snapshot, uint32_t now_ms);

// 正式遥控由唯一网页会话持有授权；停止与断线使旧代际的指令失效。
esp_err_t remote_state_accept_arm(int fd, uint32_t generation, int intensity,
                                  int steering, bool auto_mode, uint32_t now_ms);
esp_err_t remote_state_accept_control_from(int fd, uint32_t generation, int intensity,
                                           int steering, bool auto_mode, uint32_t now_ms);
// 双轴摇杆只传高层百分比；前推俯仰为负，后拉为正，旧接口保持俯仰为零。
esp_err_t remote_state_accept_arm_axes(int fd, uint32_t generation, int intensity,
                                      int steering, int pitch_percent, bool auto_mode,
                                      uint32_t now_ms);
esp_err_t remote_state_accept_control_axes_from(int fd, uint32_t generation, int intensity,
                                               int steering, int pitch_percent,
                                               bool auto_mode, uint32_t now_ms);
void remote_state_disconnect_controller(int fd);
void remote_state_disconnect_all(void);
void remote_state_publish_flight(bool enabled, bool ready, bool armed, bool active,
                                 const char *state, const char *mode, const char *fault);

// 成功返回后已持锁，调用者仅提交本轮 PWM，并必须调用 end_output；期间不得再调用状态接口。
bool remote_state_begin_output(uint32_t generation, uint32_t now_ms);
void remote_state_end_output(void);
