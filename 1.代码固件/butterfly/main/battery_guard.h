#pragma once

#include <stdbool.h>
#include <stdint.h>

// 保留已验证的电压准入和连续异常计数，台架与网页飞行共用；实飞阈值待带载确认。
#define BATTERY_GUARD_MIN_MV 7000
#define BATTERY_GUARD_MAX_MV 8600
#define BATTERY_GUARD_CONFIRM_SAMPLES 3U
#define BATTERY_GUARD_MAX_SAMPLE_AGE_MS 500U

typedef struct {
    uint32_t last_sample_ms;
    uint8_t good_count;
    uint8_t bad_count;
    bool sample_seen;
    bool qualified;
} battery_guard_t;

void battery_guard_init(battery_guard_t *guard);
void battery_guard_add_sample(battery_guard_t *guard, uint32_t now_ms,
                              bool read_ok, int battery_mv);
bool battery_guard_is_ready(const battery_guard_t *guard, uint32_t now_ms);
