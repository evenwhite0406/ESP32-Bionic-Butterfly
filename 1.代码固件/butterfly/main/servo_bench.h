#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "servo_motion.h"

typedef struct {
    servo_motion_config_t target;
    servo_motion_targets_t pulses;
    bool control_enabled;
    bool active;
    bool locked;
} servo_bench_status_t;

esp_err_t servo_bench_init(void);
void servo_bench_update(uint32_t now_ms, bool conditions_ok);
bool servo_bench_is_active(void);
esp_err_t servo_bench_force_stop(void);
// 串口只能设置运动目标，不能绕过 BOOT 启动或停止后的锁定。
esp_err_t servo_bench_set_motion_config(const servo_motion_config_t *config);
void servo_bench_get_status(servo_bench_status_t *status);
