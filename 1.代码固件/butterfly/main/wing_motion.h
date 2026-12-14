#pragma once

#include <stdint.h>

typedef struct {
    uint16_t phase;
    uint32_t cycle_count;
} wing_motion_t;

void wing_motion_init(wing_motion_t *motion);
// 原工程的 16 位共同相位、负余弦和整数四舍五入；不操作 PWM。
int16_t wing_motion_update(wing_motion_t *motion, uint16_t amplitude_us,
                          uint16_t period_ms, uint16_t dt_ms);
