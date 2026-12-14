#pragma once

#include <stdbool.h>
#include <stdint.h>

#define FLIGHT_PID_GAIN_SCALE 1000

typedef struct {
    // 增益放大 1000 倍，积分和微分的时间单位均为秒。
    int32_t kp_x1000;
    int32_t ki_x1000;
    int32_t kd_x1000;
    int32_t output_min;
    int32_t output_max;
    int32_t integral_min;
    int32_t integral_max;
} flight_pid_config_t;

typedef struct {
    flight_pid_config_t config;
    int64_t integral_term_x1000;
    int32_t previous_measurement;
    bool has_previous_measurement;
    bool initialized;
} flight_pid_t;

// 沿用 STM32 PID 的测量微分和条件积分抗饱和算法。
bool flight_pid_init(flight_pid_t *pid, const flight_pid_config_t *config);
void flight_pid_reset(flight_pid_t *pid);
int32_t flight_pid_update(flight_pid_t *pid, int32_t setpoint,
                          int32_t measurement, uint16_t dt_ms);
