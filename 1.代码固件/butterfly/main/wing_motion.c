#include "wing_motion.h"

#include <math.h>

#include "flight_params.h"

void wing_motion_init(wing_motion_t *motion)
{
    *motion = (wing_motion_t) {0};
}

int16_t wing_motion_update(wing_motion_t *motion, uint16_t amplitude_us,
                          uint16_t period_ms, uint16_t dt_ms)
{
    if (period_ms < FLIGHT_MIN_PERIOD_MS) {
        period_ms = FLIGHT_MIN_PERIOD_MS;
    }
    if (amplitude_us > FLIGHT_MAX_AMPLITUDE_US) {
        amplitude_us = FLIGHT_MAX_AMPLITUDE_US;
    }
    const uint16_t previous = motion->phase;
    motion->phase = (uint16_t)((uint32_t)motion->phase
                             + (uint32_t)dt_ms * 65536U / period_ms);
    if (motion->phase < previous) {
        motion->cycle_count++;
    }
    const float angle = (float)motion->phase * FLIGHT_TWO_PI / 65536.0f;
    const float value = -cosf(angle) * amplitude_us;
    return (int16_t)(value >= 0.0f ? value + 0.5f : value - 0.5f);
}
