#pragma once

#include <stdint.h>

typedef struct {
    uint16_t left_center_us;
    uint16_t right_center_us;
    uint16_t amplitude_us;
    int16_t turn_us;
    int16_t pitch_us;
    int16_t static_offset_us;
} flight_mix_input_t;

typedef struct {
    uint16_t left_us;
    uint16_t right_us;
} flight_pulses_t;

// 先限制半幅、差动、偏置和中位，再逐路限制最终脉宽。
flight_pulses_t flight_mixer_apply(const flight_mix_input_t *input, int16_t wave_us);
