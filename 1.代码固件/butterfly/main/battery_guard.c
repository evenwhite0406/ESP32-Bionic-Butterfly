#include "battery_guard.h"

void battery_guard_init(battery_guard_t *guard)
{
    *guard = (battery_guard_t){0};
}

void battery_guard_add_sample(battery_guard_t *guard, uint32_t now_ms,
                              bool read_ok, int battery_mv)
{
    // 中断采样后须重新确认，不能用一条新读数恢复旧的准入状态。
    if (guard->sample_seen
        && (uint32_t)(now_ms - guard->last_sample_ms) > BATTERY_GUARD_MAX_SAMPLE_AGE_MS) {
        guard->good_count = 0;
        guard->bad_count = 0;
        guard->qualified = false;
    }
    guard->sample_seen = true;
    guard->last_sample_ms = now_ms;

    bool normal = read_ok && battery_mv >= BATTERY_GUARD_MIN_MV
                  && battery_mv <= BATTERY_GUARD_MAX_MV;
    if (normal) {
        guard->bad_count = 0;
        if (guard->good_count < BATTERY_GUARD_CONFIRM_SAMPLES) {
            guard->good_count++;
        }
        if (guard->good_count >= BATTERY_GUARD_CONFIRM_SAMPLES) {
            guard->qualified = true;
        }
    } else {
        guard->good_count = 0;
        if (guard->bad_count < BATTERY_GUARD_CONFIRM_SAMPLES) {
            guard->bad_count++;
        }
        // 已运行时允许一两次孤立异常，连续第三次异常才撤销准入。
        if (guard->bad_count >= BATTERY_GUARD_CONFIRM_SAMPLES) {
            guard->qualified = false;
        }
    }
}

bool battery_guard_is_ready(const battery_guard_t *guard, uint32_t now_ms)
{
    return guard->qualified && guard->sample_seen
           && (uint32_t)(now_ms - guard->last_sample_ms) <= BATTERY_GUARD_MAX_SAMPLE_AGE_MS;
}
