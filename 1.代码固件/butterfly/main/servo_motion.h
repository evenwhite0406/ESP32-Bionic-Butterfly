#pragma once

#include <stdbool.h>
#include <stdint.h>

// 已验证的空载小幅曲线保留，运动控制模式也从这组参数开始。
#define SERVO_MOTION_AMPLITUDE_US 20U
#define SERVO_MOTION_CENTER_HOLD_MS 1000U
#define SERVO_MOTION_PERIOD_MS 2000U
#define SERVO_MOTION_UPDATE_INTERVAL_MS 10U

// 空载调参范围，尚未取得翼架和连杆的安全行程。
#define SERVO_MOTION_MAX_AMPLITUDE_US 20U
#define SERVO_MOTION_MIN_PERIOD_MS 1000U
#define SERVO_MOTION_MAX_PERIOD_MS 4000U
#define SERVO_MOTION_MAX_TURN_US 10
#define SERVO_MOTION_MAX_PITCH_US 10
#define SERVO_MOTION_PARAMETER_SLEW_US_PER_S 10.0f
#define SERVO_MOTION_PERIOD_SLEW_MS_PER_S 500.0f
#define SERVO_MOTION_PULSE_SLEW_US_PER_S 300.0f
#define SERVO_MOTION_MAX_STEP_MS 20U

typedef struct {
    uint16_t h1_pulse_us;
    uint16_t h2_pulse_us;
} servo_motion_targets_t;

typedef struct {
    uint16_t amplitude_us;
    uint16_t period_ms;
    int16_t turn_us;
    int16_t pitch_us;
} servo_motion_config_t;

// 纯运动状态由台架模块持有；只允许主循环串行修改。
typedef struct {
    servo_motion_config_t target;
    float amplitude_us;
    float period_ms;
    float turn_us;
    float pitch_us;
    float phase;
    float h1_pulse_us;
    float h2_pulse_us;
    uint32_t started_ms;
    uint32_t last_update_ms;
} servo_motion_control_t;

// 根据本次启动后的经过时间计算目标脉宽，不访问硬件，也不阻塞主循环。
uint16_t servo_motion_pulse_us(uint32_t elapsed_ms);
// 参考 STM32 的左右方向系数，由同一相位生成左正、右反的两个目标。
servo_motion_targets_t servo_motion_targets(uint32_t elapsed_ms);

// 参数校验失败时拒绝整组命令，不静默截断或改变原目标。
bool servo_motion_config_valid(const servo_motion_config_t *config);
void servo_motion_control_init(servo_motion_control_t *control);
bool servo_motion_control_set_config(servo_motion_control_t *control,
                                     const servo_motion_config_t *config);
// 启动保留已设置的目标参数，从中位和零幅度开始；不操作 PWM。
void servo_motion_control_start(servo_motion_control_t *control, uint32_t now_ms);
servo_motion_targets_t servo_motion_control_update(servo_motion_control_t *control,
                                                   uint32_t now_ms);
