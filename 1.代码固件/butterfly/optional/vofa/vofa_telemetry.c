#include "vofa_telemetry.h"

#include <stdio.h>

#include "servo_bench.h"

#define VOFA_TELEMETRY_INTERVAL_MS 50U

static bool stream_enabled = true;
static uint32_t last_frame_ms;

void vofa_telemetry_set_enabled(bool enabled)
{
    stream_enabled = enabled;
}

bool vofa_telemetry_is_enabled(void)
{
    return stream_enabled;
}

void vofa_telemetry_update(uint32_t now_ms, int battery_mv, bool battery_valid)
{
    if (!stream_enabled || (uint32_t)(now_ms - last_frame_ms) < VOFA_TELEMETRY_INTERVAL_MS) {
        return;
    }
    last_frame_ms = now_ms;
    servo_bench_status_t status;
    servo_bench_get_status(&status);

    // 通道顺序：左目标、右目标、电压、电压有效、PWM 开启、半幅、周期、差动、偏置、锁定。
    // 脉宽是软件命令目标，不是舵机位置反馈；关闭 PWM 时两个脉宽通道报告零。
    printf("motion:%u,%u,%d,%u,%u,%u,%u,%d,%d,%u\n",
           status.active ? (unsigned)status.pulses.h1_pulse_us : 0U,
           status.active ? (unsigned)status.pulses.h2_pulse_us : 0U,
           battery_mv, battery_valid ? 1U : 0U, status.active ? 1U : 0U,
           (unsigned)status.target.amplitude_us, (unsigned)status.target.period_ms,
           (int)status.target.turn_us, (int)status.target.pitch_us, status.locked ? 1U : 0U);
}
