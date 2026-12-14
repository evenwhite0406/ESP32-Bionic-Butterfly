#pragma once

#include <stdint.h>

#include "esp_err.h"

#define SERVO_PWM_FREQUENCY_HZ 333U
#define SERVO_PWM_CENTER_US 1520U
#define SERVO_PWM_MIN_US 1470U
#define SERVO_PWM_MAX_US 1570U

typedef enum {
    SERVO_PWM_OUTPUT_H1 = 1,
    SERVO_PWM_OUTPUT_H2 = 2,
    SERVO_PWM_OUTPUT_BOTH = 3,
} servo_pwm_output_t;

// 台架只初始化选中的接口；双路使用同一定时器，未选接口保持板级低电平。
esp_err_t servo_pwm_init(servo_pwm_output_t output);
// 正式飞行沿用 STM32 的 50 Hz 和 500～2500 微秒，初始化后仍不输出 PWM。
esp_err_t servo_pwm_init_flight(void);
// 主循环成对提交左右目标，单路模式忽略未选接口；更新失败会尝试关闭所有已配置输出。
esp_err_t servo_pwm_set_pulses_us(uint16_t h1_pulse_us, uint16_t h2_pulse_us);
// 更新与停止接口由主循环串行调用，不允许多个任务同时操作 PWM 通道。
esp_err_t servo_pwm_stop(void);
