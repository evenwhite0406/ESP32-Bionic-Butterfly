#include "servo_motion.h"
#include "servo_pwm.h"

#define CHECK(condition) do { if (!(condition)) return __LINE__; } while (0)

static float absolute(float value)
{
    return value < 0.0f ? -value : value;
}

static bool near(float actual, float expected, float tolerance)
{
    return absolute(actual - expected) <= tolerance;
}

static bool same_config(servo_motion_config_t left, servo_motion_config_t right)
{
    return left.amplitude_us == right.amplitude_us
           && left.period_ms == right.period_ms
           && left.turn_us == right.turn_us
           && left.pitch_us == right.pitch_us;
}

static int pulse_difference(uint16_t left, uint16_t right)
{
    const int difference = (int)left - (int)right;
    return difference < 0 ? -difference : difference;
}

static float forward_phase_delta(float before, float after)
{
    float difference = after - before;
    if (difference < 0.0f) {
        difference += 1.0f;
    }
    return difference;
}

static void advance(servo_motion_control_t *control, uint32_t start_ms,
                    uint32_t first_elapsed_ms, uint32_t last_elapsed_ms)
{
    for (uint32_t elapsed_ms = first_elapsed_ms; elapsed_ms <= last_elapsed_ms;
         elapsed_ms += SERVO_MOTION_UPDATE_INTERVAL_MS) {
        (void)servo_motion_control_update(control, start_ms + elapsed_ms);
    }
}

int test_existing_stateless_curve(void)
{
    const uint32_t times[] = {0U, 999U, 1000U, 1500U, 2000U, 2500U, 3000U};
    const uint16_t left[] = {1520U, 1520U, 1520U, 1540U, 1520U, 1500U, 1520U};
    for (unsigned index = 0; index < sizeof(times) / sizeof(times[0]); ++index) {
        const servo_motion_targets_t targets = servo_motion_targets(times[index]);
        CHECK(targets.h1_pulse_us == left[index]);
        CHECK(targets.h2_pulse_us == 3040U - left[index]);
        CHECK(servo_motion_pulse_us(times[index]) == targets.h1_pulse_us);
    }
    return 0;
}

int test_invalid_config_is_atomic(void)
{
    servo_motion_control_t control;
    servo_motion_control_init(&control);
    CHECK(control.target.amplitude_us == 20U);
    CHECK(control.target.period_ms == 2000U);
    CHECK(control.target.turn_us == 0);
    CHECK(control.target.pitch_us == 0);
    servo_motion_control_start(&control, 0U);
    advance(&control, 0U, 10U, 2500U);

    const servo_motion_config_t original = control.target;
    const float original_phase = control.phase;
    const float original_amplitude = control.amplitude_us;
    const servo_motion_config_t invalid[] = {
        {21U, 2000U, 0, 0},
        {20U, 999U, 0, 0},
        {20U, 4001U, 0, 0},
        {20U, 2000U, 11, 0},
        {20U, 2000U, -11, 0},
        {20U, 2000U, 0, 11},
        {20U, 2000U, 0, -11},
        {5U, 2000U, 6, 0},
        {0U, 2000U, -1, 0},
        {20U, 2000U, -32768, 0},
    };
    for (unsigned index = 0; index < sizeof(invalid) / sizeof(invalid[0]); ++index) {
        CHECK(!servo_motion_config_valid(&invalid[index]));
        CHECK(!servo_motion_control_set_config(&control, &invalid[index]));
        CHECK(same_config(control.target, original));
        CHECK(control.phase == original_phase);
        CHECK(control.amplitude_us == original_amplitude);
    }
    CHECK(!servo_motion_config_valid((const servo_motion_config_t *)0));
    CHECK(!servo_motion_control_set_config(&control, (const servo_motion_config_t *)0));
    CHECK(same_config(control.target, original));
    return 0;
}

int test_center_hold_and_parameter_ramp(void)
{
    servo_motion_control_t control;
    servo_motion_control_init(&control);
    servo_motion_control_start(&control, 700U);
    for (uint32_t elapsed_ms = 0U; elapsed_ms < 1000U; elapsed_ms += 10U) {
        const servo_motion_targets_t targets = servo_motion_control_update(&control,
                                                                           700U + elapsed_ms);
        CHECK(targets.h1_pulse_us == 1520U && targets.h2_pulse_us == 1520U);
        CHECK(control.amplitude_us == 0.0f);
        CHECK(control.turn_us == 0.0f && control.pitch_us == 0.0f);
        CHECK(control.phase == 0.0f);
    }
    float previous_amplitude = 0.0f;
    for (uint32_t elapsed_ms = 1000U; elapsed_ms <= 3500U; elapsed_ms += 10U) {
        (void)servo_motion_control_update(&control, 700U + elapsed_ms);
        CHECK(control.amplitude_us >= previous_amplitude);
        CHECK(control.amplitude_us - previous_amplitude <= 0.101f);
        previous_amplitude = control.amplitude_us;
    }
    CHECK(near(control.amplitude_us, 20.0f, 0.001f));
    return 0;
}

int test_period_change_preserves_phase(void)
{
    servo_motion_control_t control;
    servo_motion_control_init(&control);
    servo_motion_control_start(&control, 0U);
    advance(&control, 0U, 10U, 4440U);
    const float previous_phase = control.phase;
    const float previous_period = control.period_ms;
    const float previous_amplitude = control.amplitude_us;
    const servo_motion_config_t command = {20U, 1000U, 0, 0};
    CHECK(servo_motion_control_set_config(&control, &command));
    CHECK(control.phase == previous_phase);
    CHECK(control.period_ms == previous_period);
    CHECK(control.amplitude_us == previous_amplitude);

    const servo_motion_targets_t before = servo_motion_control_update(&control, 4440U);
    const servo_motion_targets_t after = servo_motion_control_update(&control, 4450U);
    CHECK(near(previous_period - control.period_ms, 5.0f, 0.02f));
    CHECK(near(forward_phase_delta(previous_phase, control.phase),
               10.0f / control.period_ms, 0.00002f));
    CHECK(pulse_difference(before.h1_pulse_us, after.h1_pulse_us) <= 4);
    CHECK(pulse_difference(before.h2_pulse_us, after.h2_pulse_us) <= 4);
    return 0;
}

int test_positive_turn_changes_amplitudes(void)
{
    servo_motion_control_t control;
    servo_motion_control_init(&control);
    const servo_motion_config_t command = {20U, 2000U, 10, 0};
    CHECK(servo_motion_control_set_config(&control, &command));
    servo_motion_control_start(&control, 0U);
    advance(&control, 0U, 10U, 5000U);
    unsigned left_excursion = 0U;
    unsigned right_excursion = 0U;
    for (uint32_t now_ms = 5010U; now_ms <= 9010U; now_ms += 10U) {
        const servo_motion_targets_t targets = servo_motion_control_update(&control, now_ms);
        const unsigned left = (unsigned)pulse_difference(targets.h1_pulse_us, 1520U);
        const unsigned right = (unsigned)pulse_difference(targets.h2_pulse_us, 1520U);
        if (left > left_excursion) left_excursion = left;
        if (right > right_excursion) right_excursion = right;
    }
    CHECK(left_excursion >= 29U && left_excursion <= 30U);
    CHECK(right_excursion >= 9U && right_excursion <= 10U);
    CHECK(left_excursion > right_excursion);
    return 0;
}

int test_positive_pitch_shifts_opposite_centers(void)
{
    servo_motion_control_t control;
    servo_motion_control_init(&control);
    const servo_motion_config_t command = {0U, 2000U, 0, 10};
    CHECK(servo_motion_control_set_config(&control, &command));
    servo_motion_control_start(&control, 0U);
    advance(&control, 0U, 10U, 3000U);
    const servo_motion_targets_t targets = servo_motion_control_update(&control, 3010U);
    CHECK(targets.h1_pulse_us == 1510U);
    CHECK(targets.h2_pulse_us == 1530U);
    CHECK(near(control.pitch_us, 10.0f, 0.001f));
    return 0;
}

int test_negative_turn_reverses_amplitude_difference(void)
{
    servo_motion_control_t control;
    servo_motion_control_init(&control);
    const servo_motion_config_t command = {20U, 2000U, -10, 0};
    CHECK(servo_motion_control_set_config(&control, &command));
    servo_motion_control_start(&control, 0U);
    advance(&control, 0U, 10U, 5000U);
    unsigned left_excursion = 0U;
    unsigned right_excursion = 0U;
    for (uint32_t now_ms = 5010U; now_ms <= 9010U; now_ms += 10U) {
        const servo_motion_targets_t targets = servo_motion_control_update(&control, now_ms);
        const unsigned left = (unsigned)pulse_difference(targets.h1_pulse_us, 1520U);
        const unsigned right = (unsigned)pulse_difference(targets.h2_pulse_us, 1520U);
        if (left > left_excursion) left_excursion = left;
        if (right > right_excursion) right_excursion = right;
    }
    CHECK(left_excursion >= 9U && left_excursion <= 10U);
    CHECK(right_excursion >= 29U && right_excursion <= 30U);
    CHECK(right_excursion > left_excursion);
    return 0;
}

int test_negative_pitch_reverses_center_offsets(void)
{
    servo_motion_control_t control;
    servo_motion_control_init(&control);
    const servo_motion_config_t command = {0U, 2000U, 0, -10};
    CHECK(servo_motion_control_set_config(&control, &command));
    servo_motion_control_start(&control, 0U);
    advance(&control, 0U, 10U, 3000U);
    const servo_motion_targets_t targets = servo_motion_control_update(&control, 3010U);
    CHECK(targets.h1_pulse_us == 1530U);
    CHECK(targets.h2_pulse_us == 1510U);
    CHECK(near(control.pitch_us, -10.0f, 0.001f));
    return 0;
}

int test_config_extremes_stay_within_driver_limits(void)
{
    servo_motion_control_t control;
    servo_motion_control_init(&control);
    servo_motion_control_start(&control, 0U);
    const servo_motion_config_t commands[] = {
        {20U, 1000U, 10, 10},
        {20U, 1000U, -10, -10},
        {20U, 4000U, 10, -10},
        {20U, 4000U, -10, 10},
        {10U, 1000U, -10, 10},
        {0U, 4000U, 0, -10},
        {0U, 1000U, 0, 10},
    };
    uint32_t now_ms = 0U;
    servo_motion_targets_t previous = servo_motion_control_update(&control, now_ms);
    for (unsigned index = 0; index < sizeof(commands) / sizeof(commands[0]); ++index) {
        CHECK(servo_motion_config_valid(&commands[index]));
        CHECK(servo_motion_control_set_config(&control, &commands[index]));
        for (unsigned step = 0; step < 1600U; ++step) {
            now_ms += 10U;
            const servo_motion_targets_t targets = servo_motion_control_update(&control, now_ms);
            CHECK(targets.h1_pulse_us >= SERVO_PWM_MIN_US);
            CHECK(targets.h1_pulse_us <= SERVO_PWM_MAX_US);
            CHECK(targets.h2_pulse_us >= SERVO_PWM_MIN_US);
            CHECK(targets.h2_pulse_us <= SERVO_PWM_MAX_US);
            CHECK(pulse_difference(previous.h1_pulse_us, targets.h1_pulse_us) <= 4);
            CHECK(pulse_difference(previous.h2_pulse_us, targets.h2_pulse_us) <= 4);
            CHECK(control.amplitude_us >= 0.0f && control.amplitude_us <= 20.001f);
            CHECK(absolute(control.turn_us) <= control.amplitude_us + 0.001f);
            previous = targets;
        }
    }
    return 0;
}

int test_center_command_returns_gradually(void)
{
    servo_motion_control_t control;
    servo_motion_control_init(&control);
    const servo_motion_config_t moving = {20U, 2000U, 10, 10};
    CHECK(servo_motion_control_set_config(&control, &moving));
    servo_motion_control_start(&control, 0U);
    advance(&control, 0U, 10U, 4350U);
    const float previous_amplitude = control.amplitude_us;
    const float previous_pitch = control.pitch_us;
    const float previous_phase = control.phase;
    const servo_motion_config_t center = {0U, 2000U, 0, 0};
    CHECK(servo_motion_control_set_config(&control, &center));
    CHECK(control.amplitude_us == previous_amplitude);
    CHECK(control.pitch_us == previous_pitch);
    CHECK(control.phase == previous_phase);
    servo_motion_targets_t previous = servo_motion_control_update(&control, 4350U);
    for (uint32_t now_ms = 4360U; now_ms <= 7500U; now_ms += 10U) {
        const servo_motion_targets_t targets = servo_motion_control_update(&control, now_ms);
        CHECK(pulse_difference(previous.h1_pulse_us, targets.h1_pulse_us) <= 4);
        CHECK(pulse_difference(previous.h2_pulse_us, targets.h2_pulse_us) <= 4);
        previous = targets;
    }
    CHECK(control.amplitude_us == 0.0f);
    CHECK(control.turn_us == 0.0f && control.pitch_us == 0.0f);
    CHECK(previous.h1_pulse_us == 1520U && previous.h2_pulse_us == 1520U);
    return 0;
}

int test_long_delay_does_not_catch_up(void)
{
    servo_motion_control_t control;
    servo_motion_control_init(&control);
    servo_motion_control_start(&control, 0U);
    advance(&control, 0U, 10U, 1230U);
    const float previous_phase = control.phase;
    const float previous_amplitude = control.amplitude_us;
    const float previous_period = control.period_ms;
    const servo_motion_targets_t previous = servo_motion_control_update(&control, 1230U);
    const servo_motion_config_t command = {20U, 4000U, 10, 10};
    CHECK(servo_motion_control_set_config(&control, &command));
    const servo_motion_targets_t targets = servo_motion_control_update(&control, 51230U);
    CHECK(control.amplitude_us - previous_amplitude <= 0.201f);
    CHECK(control.period_ms - previous_period <= 10.01f);
    CHECK(forward_phase_delta(previous_phase, control.phase) <= 0.02001f);
    CHECK(pulse_difference(previous.h1_pulse_us, targets.h1_pulse_us) <= 7);
    CHECK(pulse_difference(previous.h2_pulse_us, targets.h2_pulse_us) <= 7);
    const float phase_after = control.phase;
    const float amplitude_after = control.amplitude_us;
    const servo_motion_targets_t repeated = servo_motion_control_update(&control, 51230U);
    CHECK(control.phase == phase_after && control.amplitude_us == amplitude_after);
    CHECK(repeated.h1_pulse_us == targets.h1_pulse_us);
    CHECK(repeated.h2_pulse_us == targets.h2_pulse_us);
    return 0;
}

int test_clock_wrap_and_restart(void)
{
    servo_motion_control_t wrapping;
    servo_motion_control_t ordinary;
    servo_motion_control_init(&wrapping);
    servo_motion_control_init(&ordinary);
    const servo_motion_config_t command = {20U, 3000U, -10, 10};
    CHECK(servo_motion_control_set_config(&wrapping, &command));
    CHECK(servo_motion_control_set_config(&ordinary, &command));
    const uint32_t start_ms = UINT32_MAX - 500U;
    servo_motion_control_start(&wrapping, start_ms);
    servo_motion_control_start(&ordinary, 0U);
    CHECK(same_config(wrapping.target, command));
    for (uint32_t elapsed_ms = 0U; elapsed_ms <= 5000U; elapsed_ms += 10U) {
        const servo_motion_targets_t wrapped = servo_motion_control_update(&wrapping,
                                                                           start_ms + elapsed_ms);
        const servo_motion_targets_t normal = servo_motion_control_update(&ordinary, elapsed_ms);
        CHECK(wrapped.h1_pulse_us == normal.h1_pulse_us);
        CHECK(wrapped.h2_pulse_us == normal.h2_pulse_us);
        CHECK(near(wrapping.phase, ordinary.phase, 0.000001f));
        CHECK(near(wrapping.amplitude_us, ordinary.amplitude_us, 0.000001f));
    }
    servo_motion_control_start(&wrapping, 10000U);
    CHECK(same_config(wrapping.target, command));
    CHECK(wrapping.phase == 0.0f && wrapping.amplitude_us == 0.0f);
    CHECK(wrapping.turn_us == 0.0f && wrapping.pitch_us == 0.0f);
    const servo_motion_targets_t restarted = servo_motion_control_update(&wrapping, 10010U);
    CHECK(restarted.h1_pulse_us == 1520U && restarted.h2_pulse_us == 1520U);
    return 0;
}
