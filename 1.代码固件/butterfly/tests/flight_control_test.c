#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "flight_control.h"
#include "flight_params.h"
#include "Butterfly.h"

#define CHECK(expression) do { if (!(expression)) return __LINE__; } while (0)

void reference_flight_init(void);
void reference_flight_update(const flight_control_input_t *input,
                             flight_control_output_t *output, uint32_t *cycles);
extern uint16_t reference_left_pulse;
extern uint16_t reference_right_pulse;

int test_wing_and_mixer_reference_parity(void)
{
    const uint16_t periods[] = {100, 350, 400, 450, 1000};
    const uint16_t amplitudes[] = {0, 10, 250, 666, 1000};
    const int16_t turns[] = {-600, -166, -50, 0, 50, 166, 600};
    for (unsigned scenario = 0; scenario < 35; ++scenario) {
        wing_motion_t motion;
        wing_motion_init(&motion);
        const uint16_t period = periods[scenario % 5];
        const uint16_t amplitude = amplitudes[(scenario / 7) % 5];
        const int16_t turn = turns[scenario % 7];
        const int16_t pitch = (int16_t)((scenario % 5) * 100 - 200);
        const Butterfly_Config_t original = {1520, amplitude, period, 1, -1};
        Butterfly_Init();
        Butterfly_SetConfig(&original);
        Butterfly_SetTurn(turn);
        Butterfly_SetPitch(pitch);
        Butterfly_SetStaticOffset(350);
        Butterfly_Enable(1);
        const flight_mix_input_t mix = {
            .left_center_us = 1520, .right_center_us = 1520,
            .amplitude_us = amplitude, .turn_us = turn,
            .pitch_us = pitch, .static_offset_us = 350,
        };
        for (int index = 0; index < 500; ++index) {
            const int16_t wave = wing_motion_update(&motion, amplitude, period, 5);
            const flight_pulses_t pulses = flight_mixer_apply(&mix, wave);
            Butterfly_Update(5);
            CHECK(pulses.left_us == reference_left_pulse);
            CHECK(pulses.right_us == reference_right_pulse);
            CHECK(motion.cycle_count == Butterfly_GetCycleCount());
        }
    }
    return 0;
}

int test_flight_application_reference_parity(void)
{
    flight_control_t migrated;
    flight_control_output_t expected;
    uint32_t original_cycles = 0;
    flight_control_init(&migrated);
    reference_flight_init();
    for (int index = 0; index < 6000; ++index) {
        flight_control_input_t input = {
            .permit = index >= 20 && (index < 2600 || index >= 2620),
            .conditions_ok = index < 4500 || index >= 4520,
            .auto_mode = index >= 1200 && index < 3400,
            .generation = index < 3700 ? 1 : 2,
            .strength = (uint8_t)(index < 200 ? 100 : (index < 1000 ? 60 :
                (index < 1500 ? 0 : (index < 2100 ? 80 : (index < 2250 ? 10 : 100))))),
            .steering = (int8_t)((index / 17) % 201 - 100),
            .pitch_percent = (int8_t)((index / 41) % 201 - 100),
            .center_bias_percent = (int8_t)((index / 31) % 201 - 100),
            .roll_deg_x10 = (int16_t)(sinf(index * 0.013f) * 300.0f),
            .pitch_deg_x10 = (int16_t)(cosf(index * 0.007f) * 720.0f),
            .gyro_x_dps_x10 = (int16_t)((index * 97) % 3100 - 1550),
            .gyro_y_dps_x10 = (int16_t)((index * 79) % 2800 - 1400),
            .gyro_z_dps_x10 = (int16_t)((index * 17) % 200 - 100),
        };
        flight_control_update(&migrated, &input);
        reference_flight_update(&input, &expected, &original_cycles);
        const flight_control_output_t *actual = &migrated.output;
        if (actual->amplitude_us != expected.amplitude_us
            || actual->period_ms != expected.period_ms
            || actual->turn_us != expected.turn_us
            || actual->pitch_us != expected.pitch_us
            || actual->yaw_stabilize_us != expected.yaw_stabilize_us
            || actual->pulses.left_us != expected.pulses.left_us
            || actual->pulses.right_us != expected.pulses.right_us
            || migrated.wing.cycle_count != original_cycles) {
            printf("逐样本差分失败 index=%d A=%u/%u period=%u/%u T=%d/%d P=%d/%d L=%u/%u R=%u/%u\n",
                index, actual->amplitude_us, expected.amplitude_us,
                actual->period_ms, expected.period_ms, actual->turn_us, expected.turn_us,
                actual->pitch_us, expected.pitch_us, actual->pulses.left_us, expected.pulses.left_us,
                actual->pulses.right_us, expected.pulses.right_us);
            return __LINE__;
        }
    }
    return 0;
}

int test_flight_startup_ramp_and_period(void)
{
    flight_control_t control;
    flight_control_init(&control);
    flight_control_input_t input = {.permit = true, .conditions_ok = true,
        .generation = 1, .strength = 100};
    CHECK(!control.output.pwm_enabled && control.output.command == FLIGHT_STOP);
    for (unsigned index = 1; index <= 67; ++index) {
        flight_control_update(&control, &input);
        const unsigned expected = index * 10 > 666 ? 666 : index * 10;
        CHECK(control.output.amplitude_us == expected);
        CHECK(control.output.period_ms == 350);
        CHECK(control.output.command == FLIGHT_STRAIGHT);
        CHECK(control.output.pwm_enabled && control.output.armed);
    }
    input.strength = 60;
    flight_control_update(&control, &input);
    CHECK(control.output.amplitude_us == 666);
    CHECK(control.output.period_ms == (350 * 3 + 391) / 4);
    input.strength = 0;
    flight_control_update(&control, &input);
    CHECK(control.output.amplitude_us == 656);
    CHECK(control.output.command == FLIGHT_GLIDE);
    for (int index = 0; index < 66; ++index) flight_control_update(&control, &input);
    CHECK(control.output.amplitude_us == 0 && !control.output.active);
    CHECK(control.output.pwm_enabled);
    // 整数 3/4 滤波在慢周期附近保留原实现的末端量化差。
    CHECK(control.output.period_ms >= 447 && control.output.period_ms <= 450);
    return 0;
}

int test_flight_turn_continuity_and_yaw_override(void)
{
    flight_control_t control;
    flight_control_init(&control);
    flight_control_input_t input = {.permit = true, .conditions_ok = true,
        .generation = 1, .strength = 100};
    for (int index = 0; index < 67; ++index) flight_control_update(&control, &input);
    int previous = 167;
    for (int steering = -100; steering <= 100; ++steering) {
        input.steering = (int8_t)steering;
        flight_control_update(&control, &input);
        CHECK(control.output.turn_us <= previous);
        CHECK(control.output.turn_us >= -166 && control.output.turn_us <= 166);
        previous = control.output.turn_us;
        if (steering == -100) CHECK(control.output.turn_us == 166 && control.output.command == FLIGHT_TURN_LEFT);
        if (steering == 0) CHECK(control.output.turn_us == 0 && control.output.command == FLIGHT_STRAIGHT);
        if (steering == 100) CHECK(control.output.turn_us == -166 && control.output.command == FLIGHT_TURN_RIGHT);
    }
    input.steering = 0;
    input.gyro_z_dps_x10 = 100;
    flight_control_update(&control, &input);
    CHECK(control.output.yaw_stabilize_us == -5);
    input.steering = 30;
    flight_control_update(&control, &input);
    CHECK(control.output.yaw_stabilize_us == 0);
    return 0;
}

int test_flight_stop_and_generation_revoke(void)
{
    flight_control_t control;
    flight_control_init(&control);
    flight_control_input_t input = {.permit = true, .conditions_ok = true,
        .generation = 8, .strength = 100, .steering = -100};
    for (int index = 0; index < 90; ++index) flight_control_update(&control, &input);
    CHECK(control.output.active && control.output.amplitude_us == 666);
    input.permit = false;
    flight_control_update(&control, &input);
    CHECK(!control.output.pwm_enabled && !control.output.armed);
    CHECK(control.output.amplitude_us == 0 && control.output.command == FLIGHT_STOP);
    CHECK(control.output.turn_us == 0 && control.output.pitch_us == 0);
    input.permit = true;
    flight_control_update(&control, &input);
    CHECK(control.output.amplitude_us == 10);
    for (int index = 0; index < 20; ++index) flight_control_update(&control, &input);
    input.generation++;
    flight_control_update(&control, &input);
    CHECK(control.output.amplitude_us == 10 && control.generation == 9);
    input.conditions_ok = false;
    flight_control_update(&control, &input);
    CHECK(!control.output.pwm_enabled && control.output.command == FLIGHT_STOP);
    flight_control_stop(&control);
    CHECK(control.yaw_pid.integral_term_x1000 == 0 && control.auto_output.turn_us == 0);
    return 0;
}

int test_flight_auto_transition(void)
{
    flight_control_t control;
    flight_control_init(&control);
    flight_control_input_t input = {.permit = true, .conditions_ok = true,
        .generation = 1, .strength = 100, .auto_mode = true};
    flight_control_update(&control, &input);
    CHECK(flight_stabilizer_get_state(&control.stabilizer) == FLIGHT_STABILIZER_RECOVERY);
    CHECK(control.auto_blend == 1000);
    for (int index = 0; index < 240; ++index) flight_control_update(&control, &input);
    CHECK(flight_stabilizer_get_state(&control.stabilizer) == FLIGHT_STABILIZER_AUTO);
    input.auto_mode = false;
    flight_control_update(&control, &input);
    CHECK(flight_stabilizer_get_state(&control.stabilizer) == FLIGHT_STABILIZER_MANUAL);
    CHECK(control.auto_blend == 0);
    input.auto_mode = true;
    input.roll_deg_x10 = 120;
    flight_control_update(&control, &input);
    CHECK(flight_stabilizer_get_state(&control.stabilizer) == FLIGHT_STABILIZER_AUTO);
    CHECK(control.auto_blend > 0 && control.auto_blend < 1000);
    return 0;
}
