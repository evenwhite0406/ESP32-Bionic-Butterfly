#include "flight_mixer.h"

#include "flight_params.h"

static int32_t clamp(int32_t value, int32_t minimum, int32_t maximum)
{
    return value < minimum ? minimum : value > maximum ? maximum : value;
}

flight_pulses_t flight_mixer_apply(const flight_mix_input_t *input, int16_t wave_us)
{
    const int32_t amplitude = clamp(input->amplitude_us, 0, FLIGHT_MAX_AMPLITUDE_US);
    const int32_t turn = clamp(input->turn_us, -FLIGHT_TURN_LIMIT_US, FLIGHT_TURN_LIMIT_US);
    const int32_t pitch = clamp(input->pitch_us, -FLIGHT_PITCH_LIMIT_US, FLIGHT_PITCH_LIMIT_US);
    const int32_t offset = clamp(input->static_offset_us,
                                 -FLIGHT_STATIC_OFFSET_LIMIT_US, FLIGHT_STATIC_OFFSET_LIMIT_US);
    int32_t left = clamp(input->left_center_us,
                         FLIGHT_SERVO_CENTER_MIN_US, FLIGHT_SERVO_CENTER_MAX_US)
                   + pitch * FLIGHT_LEFT_PITCH_SIGN;
    int32_t right = clamp(input->right_center_us,
                          FLIGHT_SERVO_CENTER_MIN_US, FLIGHT_SERVO_CENTER_MAX_US)
                    + pitch * FLIGHT_RIGHT_PITCH_SIGN;
    if (amplitude == 0) {
        // 保留原工程的无动力静态混控，同时修复其静态路径未在混控层限幅的问题。
        left += offset;
        right += offset;
    } else {
        const int32_t wave = clamp(wave_us, -amplitude, amplitude);
        const int32_t left_amplitude = clamp(amplitude + turn, 0, FLIGHT_MAX_AMPLITUDE_US);
        const int32_t right_amplitude = clamp(amplitude - turn, 0, FLIGHT_MAX_AMPLITUDE_US);
        left += wave * left_amplitude / amplitude * FLIGHT_LEFT_DIRECTION;
        right += wave * right_amplitude / amplitude * FLIGHT_RIGHT_DIRECTION;
    }
    return (flight_pulses_t) {
        .left_us = (uint16_t)clamp(left, FLIGHT_SERVO_MIN_US, FLIGHT_SERVO_MAX_US),
        .right_us = (uint16_t)clamp(right, FLIGHT_SERVO_MIN_US, FLIGHT_SERVO_MAX_US),
    };
}
