#include "servo_motion.h"

#include <math.h>
#include <stddef.h>

#include "servo_pwm.h"

#define SERVO_MOTION_TWO_PI 6.28318530717958647692f
#define SERVO_MOTION_HALF_PI 1.57079632679489661923f

_Static_assert(SERVO_MOTION_PERIOD_MS > 0U, "往复周期必须为正数");
_Static_assert(SERVO_MOTION_AMPLITUDE_US > 0U
               && SERVO_PWM_CENTER_US >= SERVO_PWM_MIN_US
               && SERVO_PWM_CENTER_US <= SERVO_PWM_MAX_US
               && SERVO_MOTION_AMPLITUDE_US <= SERVO_PWM_CENTER_US - SERVO_PWM_MIN_US
               && SERVO_MOTION_AMPLITUDE_US <= SERVO_PWM_MAX_US - SERVO_PWM_CENTER_US,
               "往复幅度必须位于台架脉宽限幅内");

uint16_t servo_motion_pulse_us(uint32_t elapsed_ms)
{
    if (elapsed_ms < SERVO_MOTION_CENTER_HOLD_MS) {
        return SERVO_PWM_CENTER_US;
    }

    // 参考 STM32 的负余弦轨迹，将初相位移到中位，避免保持结束时跳到端点。
    const uint32_t phase_ms = (elapsed_ms - SERVO_MOTION_CENTER_HOLD_MS)
                              % SERVO_MOTION_PERIOD_MS;
    const float angle = (float)phase_ms * SERVO_MOTION_TWO_PI / SERVO_MOTION_PERIOD_MS
                        + SERVO_MOTION_HALF_PI;
    const float value = -cosf(angle) * SERVO_MOTION_AMPLITUDE_US;
    const int32_t offset_us = (int32_t)(value >= 0.0f ? value + 0.5f : value - 0.5f);
    return (uint16_t)((int32_t)SERVO_PWM_CENTER_US + offset_us);
}

servo_motion_targets_t servo_motion_targets(uint32_t elapsed_ms)
{
    // 保留已通过单舵机测试的曲线，仅在运动层生成参考机构的左右镜像目标。
    const uint16_t h1_pulse_us = servo_motion_pulse_us(elapsed_ms);
    const servo_motion_targets_t targets = {
        .h1_pulse_us = h1_pulse_us,
        .h2_pulse_us = (uint16_t)(2U * SERVO_PWM_CENTER_US - h1_pulse_us),
    };
    return targets;
}

static float approach(float current, float target, float step)
{
    if (target > current) {
        return target - current > step ? current + step : target;
    }
    return current - target > step ? current - step : target;
}

static uint16_t rounded_pulse(float pulse_us)
{
    if (pulse_us < SERVO_PWM_MIN_US) {
        pulse_us = SERVO_PWM_MIN_US;
    } else if (pulse_us > SERVO_PWM_MAX_US) {
        pulse_us = SERVO_PWM_MAX_US;
    }
    return (uint16_t)(pulse_us + 0.5f);
}

bool servo_motion_config_valid(const servo_motion_config_t *config)
{
    if (config == NULL || config->amplitude_us > SERVO_MOTION_MAX_AMPLITUDE_US
        || config->period_ms < SERVO_MOTION_MIN_PERIOD_MS
        || config->period_ms > SERVO_MOTION_MAX_PERIOD_MS
        || config->turn_us < -SERVO_MOTION_MAX_TURN_US
        || config->turn_us > SERVO_MOTION_MAX_TURN_US
        || config->pitch_us < -SERVO_MOTION_MAX_PITCH_US
        || config->pitch_us > SERVO_MOTION_MAX_PITCH_US) {
        return false;
    }
    const int turn = config->turn_us < 0 ? -config->turn_us : config->turn_us;
    const int pitch = config->pitch_us < 0 ? -config->pitch_us : config->pitch_us;
    const unsigned budget = config->amplitude_us + (unsigned)turn + (unsigned)pitch;
    return turn <= config->amplitude_us
           && budget <= SERVO_PWM_CENTER_US - SERVO_PWM_MIN_US
           && budget <= SERVO_PWM_MAX_US - SERVO_PWM_CENTER_US;
}

void servo_motion_control_init(servo_motion_control_t *control)
{
    *control = (servo_motion_control_t) {
        .target = {
            .amplitude_us = SERVO_MOTION_AMPLITUDE_US,
            .period_ms = SERVO_MOTION_PERIOD_MS,
        },
        .period_ms = SERVO_MOTION_PERIOD_MS,
        .h1_pulse_us = SERVO_PWM_CENTER_US,
        .h2_pulse_us = SERVO_PWM_CENTER_US,
    };
}

bool servo_motion_control_set_config(servo_motion_control_t *control,
                                     const servo_motion_config_t *config)
{
    if (!servo_motion_config_valid(config)) {
        return false;
    }
    // 只提交整组目标，参数斜坡和连续相位在下一次更新中处理。
    control->target = *config;
    return true;
}

void servo_motion_control_start(servo_motion_control_t *control, uint32_t now_ms)
{
    const servo_motion_config_t target = control->target;
    servo_motion_control_init(control);
    control->target = target;
    control->period_ms = target.period_ms;
    control->started_ms = now_ms;
    control->last_update_ms = now_ms;
}

servo_motion_targets_t servo_motion_control_update(servo_motion_control_t *control,
                                                   uint32_t now_ms)
{
    uint32_t step_ms = (uint32_t)(now_ms - control->last_update_ms);
    const uint32_t elapsed_ms = (uint32_t)(now_ms - control->started_ms);
    control->last_update_ms = now_ms;
    if (elapsed_ms <= SERVO_MOTION_CENTER_HOLD_MS) {
        return (servo_motion_targets_t) {SERVO_PWM_CENTER_US, SERVO_PWM_CENTER_US};
    }

    // 首次跨过中位保持窗口时只推进窗口结束之后的时间；延迟不补发历史目标。
    const uint32_t motion_ms = elapsed_ms - SERVO_MOTION_CENTER_HOLD_MS;
    if (step_ms > motion_ms) {
        step_ms = motion_ms;
    }
    if (step_ms > SERVO_MOTION_MAX_STEP_MS) {
        step_ms = SERVO_MOTION_MAX_STEP_MS;
    }
    const float dt_s = (float)step_ms / 1000.0f;
    const float parameter_step = SERVO_MOTION_PARAMETER_SLEW_US_PER_S * dt_s;
    control->amplitude_us = approach(control->amplitude_us,
                                    control->target.amplitude_us, parameter_step);
    control->turn_us = approach(control->turn_us, control->target.turn_us, parameter_step);
    control->pitch_us = approach(control->pitch_us, control->target.pitch_us, parameter_step);
    control->period_ms = approach(control->period_ms, control->target.period_ms,
                                 SERVO_MOTION_PERIOD_SLEW_MS_PER_S * dt_s);

    // 周期命令只改变相位推进速度，不重新按绝对时间取模，避免轨迹跳变。
    control->phase += (float)step_ms / control->period_ms;
    if (control->phase >= 1.0f) {
        control->phase -= 1.0f;
    }
    const float wave = -cosf(control->phase * SERVO_MOTION_TWO_PI + SERVO_MOTION_HALF_PI);
    float left_amplitude = control->amplitude_us + control->turn_us;
    float right_amplitude = control->amplitude_us - control->turn_us;
    if (left_amplitude < 0.0f) {
        left_amplitude = 0.0f;
    }
    if (right_amplitude < 0.0f) {
        right_amplitude = 0.0f;
    }

    // 沿用参考 STM32 的差动半幅和反向中位偏置；实际转向、俯仰效果待装翼后验证。
    const float left_target = SERVO_PWM_CENTER_US - control->pitch_us + left_amplitude * wave;
    const float right_target = SERVO_PWM_CENTER_US + control->pitch_us - right_amplitude * wave;
    const float pulse_step = SERVO_MOTION_PULSE_SLEW_US_PER_S * dt_s;
    control->h1_pulse_us = approach(control->h1_pulse_us, left_target, pulse_step);
    control->h2_pulse_us = approach(control->h2_pulse_us, right_target, pulse_step);
    return (servo_motion_targets_t) {
        .h1_pulse_us = rounded_pulse(control->h1_pulse_us),
        .h2_pulse_us = rounded_pulse(control->h2_pulse_us),
    };
}
