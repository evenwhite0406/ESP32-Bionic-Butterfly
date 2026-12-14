#include "flight_control.h"

#include "flight_params.h"

static int32_t clamp(int32_t value, int32_t minimum, int32_t maximum)
{
    return value < minimum ? minimum : value > maximum ? maximum : value;
}

static uint16_t channel_from_percent(int percent, bool centered)
{
    if (!centered) {
        return (uint16_t)(FLIGHT_CRSF_MIN
                          + clamp(percent, 0, 100) * (FLIGHT_CRSF_MAX - FLIGHT_CRSF_MIN) / 100);
    }
    percent = clamp(percent, -100, 100);
    const int32_t span = percent >= 0 ? FLIGHT_CRSF_MAX - FLIGHT_CRSF_CENTER
                                      : FLIGHT_CRSF_CENTER - FLIGHT_CRSF_MIN;
    return (uint16_t)((int32_t)FLIGHT_CRSF_CENTER + percent * span / 100);
}

static int16_t map_centered(uint16_t value, uint16_t deadband, int16_t maximum)
{
    // 先转回参考工程通道量程，再沿用其死区和剩余杆量映射。
    if (value > FLIGHT_CRSF_CENTER + deadband) {
        return (int16_t)((value - (FLIGHT_CRSF_CENTER + deadband)) * maximum
                          / (FLIGHT_CRSF_MAX - (FLIGHT_CRSF_CENTER + deadband)));
    }
    if (value < FLIGHT_CRSF_CENTER - deadband) {
        return (int16_t)-((FLIGHT_CRSF_CENTER - deadband - value) * maximum
                           / (FLIGHT_CRSF_CENTER - deadband - FLIGHT_CRSF_MIN));
    }
    return 0;
}

static int16_t map_whole(uint16_t channel, int16_t maximum)
{
    return (int16_t)(((int32_t)channel - (int32_t)FLIGHT_CRSF_MIN) * (2 * maximum)
                      / (int32_t)(FLIGHT_CRSF_MAX - FLIGHT_CRSF_MIN) - maximum);
}

static uint16_t ramp(uint16_t value, uint16_t target, uint16_t step)
{
    if (value < target) {
        return target - value > step ? value + step : target;
    }
    return value - target > step ? value - step : target;
}

static int16_t blend(int16_t manual, int16_t assisted, uint16_t fraction)
{
    const int32_t scale = (int32_t)FLIGHT_AUTO_BLEND_SCALE;
    const int32_t value = (int32_t)manual * (scale - fraction)
                           + (int32_t)assisted * fraction;
    return (int16_t)((value >= 0 ? value + scale / 2 : value - scale / 2) / scale);
}

void flight_control_stop(flight_control_t *control)
{
    // STOP 和授权撤销立即清运动目标，保持相位记忆与参考工程一致，不继续软收幅。
    control->armed = false;
    control->amplitude_us = 0;
    control->period_ms = 0;
    control->auto_blend = 0;
    control->previous_powered = false;
    control->previous_auto_mode = false;
    flight_pid_reset(&control->yaw_pid);
    flight_stabilizer_reset(&control->stabilizer, control->wing.cycle_count);
    control->auto_output = (flight_stabilizer_output_t) {0};
    control->output = (flight_control_output_t) {
        .command = FLIGHT_STOP,
        .pulses = {FLIGHT_LEFT_CENTER_US, FLIGHT_RIGHT_CENTER_US},
    };
}

void flight_control_init(flight_control_t *control)
{
    *control = (flight_control_t) {0};
    wing_motion_init(&control->wing);
    flight_stabilizer_init(&control->stabilizer, 0);
    const flight_pid_config_t yaw_config = {
        .kp_x1000 = YAW_RATE_PID_DEFAULT_KP,
        .ki_x1000 = YAW_RATE_PID_DEFAULT_KI,
        .kd_x1000 = YAW_RATE_PID_DEFAULT_KD,
        .output_min = -YAW_STABILIZE_MAX_US,
        .output_max = YAW_STABILIZE_MAX_US,
        .integral_min = -YAW_RATE_PID_INTEGRAL_LIMIT_US,
        .integral_max = YAW_RATE_PID_INTEGRAL_LIMIT_US,
    };
    flight_pid_init(&control->yaw_pid, &yaw_config);
    flight_control_stop(control);
}

void flight_control_update(flight_control_t *control, const flight_control_input_t *input)
{
    if (!input->permit || !input->conditions_ok) {
        flight_control_stop(control);
        return;
    }
    if (!control->armed || control->generation != input->generation) {
        flight_control_stop(control);
        control->armed = true;
        control->generation = input->generation;
    }

    const uint16_t ch1 = channel_from_percent(input->steering, true);
    const uint16_t ch2 = channel_from_percent(input->pitch_percent, true);
    const uint16_t ch3 = channel_from_percent(input->strength, false);
    const uint16_t ch4 = channel_from_percent(input->center_bias_percent, true);
    const bool powered = ch3 > FLIGHT_THROTTLE_START_CHANNEL;
    control->amplitude_us = ramp(control->amplitude_us,
                                 powered ? FLIGHT_BASE_AMPLITUDE_US : 0,
                                 FLIGHT_AMPLITUDE_RAMP_STEP_US);
    const uint16_t target_period = (uint16_t)(FLIGHT_SLOW_PERIOD_MS
        - (uint32_t)(ch3 - FLIGHT_CRSF_MIN) * (FLIGHT_SLOW_PERIOD_MS - FLIGHT_FAST_PERIOD_MS)
            / (FLIGHT_CRSF_MAX - FLIGHT_CRSF_MIN));
    control->period_ms = control->period_ms == 0 ? target_period
                            : (uint16_t)((control->period_ms * 3U + target_period) / 4U);

    int16_t turn = (int16_t)-map_centered(ch1, FLIGHT_DIRECTION_STICK_DEADBAND,
                                         FLIGHT_DIRECTION_MAX_US);
    int16_t pitch = map_whole(ch2, FLIGHT_MANUAL_PITCH_MAX_US);
    int16_t static_offset = 0;
    int16_t yaw = 0;
    const int16_t pilot_turn = turn;
    if (!powered) {
        // 原工程的低油门落叶混控：幅度渐减，最终按左右静态四角关系保持。
        const int16_t direction_offset = map_whole(ch1, FLIGHT_FALLING_LEAF_MAX_US);
        const int16_t pitch_offset = map_whole(ch2, FLIGHT_FALLING_LEAF_MAX_US);
        const int16_t left_offset = (int16_t)((direction_offset - pitch_offset) / 2);
        const int16_t right_offset = (int16_t)((direction_offset + pitch_offset) / 2);
        static_offset = (int16_t)((left_offset + right_offset) / 2);
        pitch = (int16_t)((right_offset - left_offset) / 2);
        turn = 0;
        flight_pid_reset(&control->yaw_pid);
        flight_stabilizer_reset(&control->stabilizer, control->wing.cycle_count);
        control->auto_output = (flight_stabilizer_output_t) {0};
        control->auto_blend = input->auto_mode ? FLIGHT_AUTO_BLEND_SCALE : 0;
        control->previous_powered = false;
        control->previous_auto_mode = input->auto_mode;
    } else {
        const bool stick_centered = ch1 >= FLIGHT_CRSF_CENTER - FLIGHT_DIRECTION_STICK_DEADBAND
                                     && ch1 <= FLIGHT_CRSF_CENTER + FLIGHT_DIRECTION_STICK_DEADBAND;
        if (!input->auto_mode && stick_centered
            && (input->gyro_z_dps_x10 > YAW_RATE_DEADBAND_DPS_X10
                || input->gyro_z_dps_x10 < -YAW_RATE_DEADBAND_DPS_X10)) {
            yaw = (int16_t)(flight_pid_update(&control->yaw_pid, 0,
                                               input->gyro_z_dps_x10, FLIGHT_CONTROL_DT_MS)
                              * YAW_STABILIZE_OUTPUT_SIGN);
        } else {
            flight_pid_reset(&control->yaw_pid);
        }
        const int16_t manual_turn = (int16_t)(turn + yaw);
        const int16_t manual_pitch = pitch;
        if (input->auto_mode && !control->previous_powered) {
            flight_stabilizer_start_recovery(&control->stabilizer, control->wing.cycle_count);
            control->auto_blend = FLIGHT_AUTO_BLEND_SCALE;
        } else if (input->auto_mode
                   && (!control->previous_auto_mode
                       || flight_stabilizer_get_state(&control->stabilizer) == FLIGHT_STABILIZER_MANUAL)) {
            flight_stabilizer_start_auto(&control->stabilizer, control->wing.cycle_count,
                                         input->roll_deg_x10, input->pitch_deg_x10);
        }
        if (!input->auto_mode) {
            control->auto_blend = 0;
            flight_stabilizer_reset(&control->stabilizer, control->wing.cycle_count);
            control->auto_output = (flight_stabilizer_output_t) {0};
        } else {
            const uint16_t blend_step = (uint16_t)((FLIGHT_AUTO_BLEND_SCALE * FLIGHT_CONTROL_DT_MS
                                                     + control->period_ms - 1U) / control->period_ms);
            control->auto_blend = ramp(control->auto_blend, FLIGHT_AUTO_BLEND_SCALE, blend_step);
            const flight_stabilizer_input_t attitude = {
                .pilot_turn_active = pilot_turn != 0,
                .pitch_target_deg_x10 = map_centered(ch2, FLIGHT_AUTO_PITCH_STICK_DEADBAND,
                                                      FLIGHT_AUTO_PITCH_TARGET_MAX_DEG_X10),
                .roll_deg_x10 = input->roll_deg_x10,
                .pitch_deg_x10 = input->pitch_deg_x10,
                .gyro_x_dps_x10 = input->gyro_x_dps_x10,
                .gyro_y_dps_x10 = input->gyro_y_dps_x10,
                .gyro_z_dps_x10 = input->gyro_z_dps_x10,
                .flap_cycle_count = control->wing.cycle_count,
                .dt_ms = FLIGHT_CONTROL_DT_MS,
            };
            flight_stabilizer_update(&control->stabilizer, &attitude, &control->auto_output);
        }
        turn = blend(manual_turn, (int16_t)(manual_turn + control->auto_output.turn_us),
                      control->auto_blend);
        pitch = blend(manual_pitch, control->auto_output.pitch_us, control->auto_blend);
        control->previous_powered = true;
        control->previous_auto_mode = input->auto_mode;
    }
    const int16_t center_offset = map_centered(ch4, FLIGHT_CENTER_OFFSET_STICK_DEADBAND,
                                                FLIGHT_CENTER_OFFSET_MAX_US);
    pitch = (int16_t)(pitch + (int32_t)center_offset * control->amplitude_us
                              / (int32_t)FLIGHT_BASE_AMPLITUDE_US);
    const int16_t wave = wing_motion_update(&control->wing, control->amplitude_us,
                                             control->period_ms, FLIGHT_CONTROL_DT_MS);
    const flight_mix_input_t mix = {
        .left_center_us = FLIGHT_LEFT_CENTER_US,
        .right_center_us = FLIGHT_RIGHT_CENTER_US,
        .amplitude_us = control->amplitude_us,
        .turn_us = turn,
        .pitch_us = pitch,
        .static_offset_us = static_offset,
    };
    control->output = (flight_control_output_t) {
        .armed = true,
        .active = control->amplitude_us != 0,
        .pwm_enabled = true,
        .command = !powered ? FLIGHT_GLIDE : pilot_turn > 0 ? FLIGHT_TURN_LEFT
                         : pilot_turn < 0 ? FLIGHT_TURN_RIGHT : FLIGHT_STRAIGHT,
        .amplitude_us = control->amplitude_us,
        .period_ms = control->period_ms,
        .turn_us = turn,
        .pitch_us = pitch,
        .yaw_stabilize_us = yaw,
        .pulses = flight_mixer_apply(&mix, wave),
    };
}

const char *flight_control_command_name(flight_command_t command)
{
    switch (command) {
    case FLIGHT_FORWARD: return "STRAIGHT";
    case FLIGHT_TURN_LEFT: return "TURN_LEFT";
    case FLIGHT_TURN_RIGHT: return "TURN_RIGHT";
    case FLIGHT_GLIDE: return "GLIDE";
    default: return "STOP";
    }
}

const char *flight_control_stage_name(const flight_control_t *control)
{
    if (!control->armed) {
        return "DISARMED";
    }
    switch (flight_stabilizer_get_state(&control->stabilizer)) {
    case FLIGHT_STABILIZER_RECOVERY: return "RECOVERY";
    case FLIGHT_STABILIZER_AUTO: return "AUTO";
    default: return control->output.active ? "FLYING" : "ARMED_IDLE";
    }
}
