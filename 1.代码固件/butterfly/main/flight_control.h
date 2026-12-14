#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "flight_mixer.h"
#include "flight_pid.h"
#include "flight_stabilizer.h"
#include "wing_motion.h"

typedef enum {
    FLIGHT_STOP = 0,
    FLIGHT_FORWARD,
    // 参考工程中前进和直线共用相同基础轨迹。
    FLIGHT_STRAIGHT = FLIGHT_FORWARD,
    FLIGHT_TURN_LEFT,
    FLIGHT_TURN_RIGHT,
    FLIGHT_GLIDE,
} flight_command_t;

typedef struct {
    bool permit;
    bool conditions_ok;
    bool auto_mode;
    uint32_t generation;
    uint8_t strength;
    int8_t steering;
    // 当前网页未提供 CH2/CH4 等价输入，主循环使用集中参数中的零给定。
    int8_t pitch_percent;
    int8_t center_bias_percent;
    int16_t roll_deg_x10;
    int16_t pitch_deg_x10;
    int16_t gyro_x_dps_x10;
    int16_t gyro_y_dps_x10;
    int16_t gyro_z_dps_x10;
} flight_control_input_t;

typedef struct {
    bool armed;
    bool active;
    bool pwm_enabled;
    flight_command_t command;
    uint16_t amplitude_us;
    uint16_t period_ms;
    int16_t turn_us;
    int16_t pitch_us;
    int16_t yaw_stabilize_us;
    flight_pulses_t pulses;
} flight_control_output_t;

typedef struct {
    bool armed;
    bool previous_powered;
    bool previous_auto_mode;
    uint32_t generation;
    uint16_t amplitude_us;
    uint16_t period_ms;
    uint16_t auto_blend;
    wing_motion_t wing;
    flight_pid_t yaw_pid;
    flight_stabilizer_t stabilizer;
    flight_stabilizer_output_t auto_output;
    flight_control_output_t output;
} flight_control_t;

void flight_control_init(flight_control_t *control);
// 只计算状态与目标，主循环是唯一最终 PWM 控制来源。
void flight_control_update(flight_control_t *control, const flight_control_input_t *input);
void flight_control_stop(flight_control_t *control);
const char *flight_control_command_name(flight_command_t command);
const char *flight_control_stage_name(const flight_control_t *control);
