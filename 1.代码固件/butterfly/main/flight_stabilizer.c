#include <math.h>
#include <stddef.h>
#include "flight_stabilizer.h"
#include "flight_params.h"

static int16_t Fc_ClampS16(int32_t value, int16_t min_value, int16_t max_value)
{
	if (value < min_value)
	{
		return min_value;
	}
	if (value > max_value)
	{
		return max_value;
	}
	return (int16_t)value;
}

static int32_t Fc_TargetDegX10ToX1000(int32_t target_deg_x10)
{
	target_deg_x10 = Fc_ClampS16(target_deg_x10,
		-FC_TARGET_LIMIT_DEG_X10, FC_TARGET_LIMIT_DEG_X10);
	return target_deg_x10 * 100;
}

static int16_t Fc_AbsS16(int16_t value)
{
	return (value < 0) ? (int16_t)-value : value;
}

static int16_t Fc_WrapAngleErrorDegX10(int32_t error_deg_x10)
{
	while (error_deg_x10 > 1800)
	{
		error_deg_x10 -= 3600;
	}
	while (error_deg_x10 < -1800)
	{
		error_deg_x10 += 3600;
	}
	return (int16_t)error_deg_x10;
}

// 继承俯仰 60° 触发、30° 退出和最多四周期后锁定的恢复规则。
static void Fc_UpdatePitchEmergency(flight_stabilizer_t *ctx, int16_t pitch_error_deg_x10,
	uint32_t flap_cycle_count)
{
	int16_t absolute_error = Fc_AbsS16(pitch_error_deg_x10);

	if (absolute_error <= FC_PITCH_EMERGENCY_EXIT_DEG_X10)
	{
		ctx->pitch_emergency_active = 0U;
		ctx->pitch_emergency_direction = 0;
		ctx->pitch_emergency_lockout = 0U;
		return;
	}

	if (ctx->pitch_emergency_active != 0U)
	{
		if ((flap_cycle_count - ctx->pitch_emergency_start_cycle_count) >=
			FC_PITCH_EMERGENCY_MAX_CYCLES)
		{
			ctx->pitch_emergency_active = 0U;
			ctx->pitch_emergency_direction = 0;
			ctx->pitch_emergency_lockout = 1U;
		}
		return;
	}

	if ((ctx->pitch_emergency_lockout == 0U) &&
		(absolute_error >= FC_PITCH_EMERGENCY_ENTER_DEG_X10))
	{
		ctx->pitch_emergency_active = 1U;
		ctx->pitch_emergency_direction = (pitch_error_deg_x10 >= 0) ? 1 : -1;
		ctx->pitch_emergency_start_cycle_count = flap_cycle_count;
	}
}

static int16_t Fc_RampS16(int16_t value, int16_t target, int16_t step)
{
	if (value < target)
	{
		return ((target - value) > step) ? (int16_t)(value + step) : target;
	}
	if (value > target)
	{
		return ((value - target) > step) ? (int16_t)(value - step) : target;
	}
	return value;
}

static int32_t Fc_RampS32(int32_t value, int32_t target, int32_t step)
{
	if (value < target)
	{
		return ((target - value) > step) ? value + step : target;
	}
	if (value > target)
	{
		return ((value - target) > step) ? value - step : target;
	}
	return value;
}

static int16_t Fc_RemoveDeadband(int16_t value, int16_t deadband)
{
	if (value > deadband)
	{
		return (int16_t)(value - deadband);
	}
	if (value < -deadband)
	{
		return (int16_t)(value + deadband);
	}
	return 0;
}

static int16_t Fc_ApplyGainX100(int16_t gain_x100, int16_t value_x10)
{
	int32_t product = (int32_t)gain_x100 * value_x10;

	if (product >= 0)
	{
		return (int16_t)((product + 500) / 1000);
	}
	return (int16_t)((product - 500) / 1000);
}

static int16_t Fc_GetFastRateExcess(int16_t rate_dps_x10, int16_t threshold_dps_x10)
{
	if (rate_dps_x10 > threshold_dps_x10)
	{
		return (int16_t)(rate_dps_x10 - threshold_dps_x10);
	}
	if (rate_dps_x10 < -threshold_dps_x10)
	{
		return (int16_t)(rate_dps_x10 + threshold_dps_x10);
	}
	return 0;
}

static void Fc_ResetAccumulator(flight_stabilizer_t *ctx)
{
	ctx->roll_sin_sum = 0.0f;
	ctx->roll_cos_sum = 0.0f;
	ctx->pitch_sum = 0;
	ctx->gyro_x_sum = 0;
	ctx->gyro_y_sum = 0;
	ctx->gyro_z_sum = 0;
	ctx->sample_count = 0;
}

static void Fc_FinalizeAverage(flight_stabilizer_t *ctx)
{
	float roll_average;
	int16_t roll_target_deg_x10;
	int16_t pitch_target_deg_x10;

	if (ctx->sample_count == 0U)
	{
		return;
	}

	roll_average = atan2f(ctx->roll_sin_sum, ctx->roll_cos_sum) * FC_RAD_TO_DEG_X10;
	ctx->roll_average_deg_x10 = (int16_t)((roll_average >= 0.0f) ?
		(roll_average + 0.5f) : (roll_average - 0.5f));
	ctx->pitch_average_deg_x10 = (int16_t)(ctx->pitch_sum / ctx->sample_count);
	ctx->gyro_x_average_dps_x10 = (int16_t)(ctx->gyro_x_sum / ctx->sample_count);
	ctx->gyro_y_average_dps_x10 = (int16_t)(ctx->gyro_y_sum / ctx->sample_count);
	ctx->gyro_z_average_dps_x10 = (int16_t)(ctx->gyro_z_sum / ctx->sample_count);
	ctx->average_valid = 1U;

	if (ctx->state == FLIGHT_STABILIZER_RECOVERY)
	{
		if (ctx->recovery_elapsed_cycles < 255U)
		{
			ctx->recovery_elapsed_cycles++;
		}
		roll_target_deg_x10 = (int16_t)(ctx->roll_target_deg_x1000 / 100);
		pitch_target_deg_x10 = (int16_t)(ctx->pitch_target_deg_x1000 / 100);
		if ((Fc_AbsS16((int16_t)(ctx->roll_average_deg_x10 - roll_target_deg_x10)) <=
			FC_RECOVERY_EXIT_ERROR_DEG_X10) &&
			(Fc_AbsS16((int16_t)(ctx->pitch_average_deg_x10 - pitch_target_deg_x10)) <=
			FC_RECOVERY_EXIT_ERROR_DEG_X10))
		{
			if (ctx->recovery_stable_cycles < 255U)
			{
				ctx->recovery_stable_cycles++;
			}
		}
		else
		{
			ctx->recovery_stable_cycles = 0U;
		}

		if ((ctx->recovery_stable_cycles >= FC_RECOVERY_STABLE_CYCLES) ||
			(ctx->recovery_elapsed_cycles >= FC_RECOVERY_MAX_CYCLES))
		{
			ctx->state = FLIGHT_STABILIZER_AUTO;
		}
	}
}

// 按完整扑翼周期平均，第一段不完整周期不参与均值；横滚用圆周均值。
static void Fc_UpdateCycleAverage(flight_stabilizer_t *ctx, const flight_stabilizer_input_t *input)
{
	float roll_rad;

	if (input->flap_cycle_count != ctx->last_flap_cycle_count)
	{
		if (ctx->cycle_synchronized != 0U)
		{
			Fc_FinalizeAverage(ctx);
		}
		else
		{
			ctx->cycle_synchronized = 1U;
		}
		Fc_ResetAccumulator(ctx);
		ctx->last_flap_cycle_count = input->flap_cycle_count;
	}

	roll_rad = (float)input->roll_deg_x10 * FC_DEG_X10_TO_RAD;
	ctx->roll_sin_sum += sinf(roll_rad);
	ctx->roll_cos_sum += cosf(roll_rad);
	ctx->pitch_sum += input->pitch_deg_x10;
	ctx->gyro_x_sum += input->gyro_x_dps_x10;
	ctx->gyro_y_sum += input->gyro_y_dps_x10;
	ctx->gyro_z_sum += input->gyro_z_dps_x10;
	if (ctx->sample_count < 65535U)
	{
		ctx->sample_count++;
	}
}

void flight_stabilizer_init(flight_stabilizer_t *ctx, uint32_t flap_cycle_count)
{
    if (ctx == NULL) return;
    const flight_stabilizer_config_t defaults = {
        .roll_angle_kp_x100 = FC_ROLL_ANGLE_KP_X100,
        .roll_rate_kd_x100 = FC_ROLL_RATE_KD_X100,
        .pitch_angle_kp_x100 = FC_PITCH_ANGLE_KP_X100,
        .pitch_rate_kd_x100 = FC_PITCH_RATE_KD_X100,
        .yaw_rate_kp_x100 = FC_YAW_RATE_KP_X100,
        .roll_fast_rate_threshold_dps_x10 = FC_ROLL_FAST_RATE_THRESHOLD_DPS_X10,
        .pitch_fast_rate_threshold_dps_x10 = FC_PITCH_FAST_RATE_THRESHOLD_DPS_X10,
        .launch_roll_target_deg_x10 = FC_LAUNCH_ROLL_TARGET_DEG_X10,
        .launch_pitch_target_deg_x10 = FC_LAUNCH_PITCH_TARGET_DEG_X10,
        .auto_roll_target_deg_x10 = FC_AUTO_ROLL_TARGET_DEG_X10,
        .auto_pitch_target_deg_x10 = FC_AUTO_PITCH_TARGET_DEG_X10,
    };
    ctx->config = defaults;
    flight_stabilizer_reset(ctx, flap_cycle_count);
}

void flight_stabilizer_reset(flight_stabilizer_t *ctx, uint32_t flap_cycle_count)
{
    if (ctx == NULL) return;
	ctx->state = FLIGHT_STABILIZER_MANUAL;
	ctx->roll_target_deg_x1000 = 0;
	ctx->pitch_target_deg_x1000 = 0;
	ctx->turn_output_us = 0;
	ctx->pitch_output_us = 0;
	ctx->last_flap_cycle_count = flap_cycle_count;
	ctx->cycle_synchronized = 0U;
	ctx->average_valid = 0U;
	ctx->recovery_stable_cycles = 0U;
	ctx->recovery_elapsed_cycles = 0U;
	ctx->pitch_emergency_active = 0U;
	ctx->pitch_emergency_direction = 0;
	ctx->pitch_emergency_lockout = 0U;
	ctx->pitch_emergency_start_cycle_count = flap_cycle_count;
	Fc_ResetAccumulator(ctx);
}

void flight_stabilizer_start_recovery(flight_stabilizer_t *ctx, uint32_t flap_cycle_count)
{
    if (ctx == NULL) return;
	flight_stabilizer_reset(ctx, flap_cycle_count);
	ctx->state = FLIGHT_STABILIZER_RECOVERY;
	ctx->roll_target_deg_x1000 = Fc_TargetDegX10ToX1000(
		ctx->config.launch_roll_target_deg_x10);
	ctx->pitch_target_deg_x1000 = Fc_TargetDegX10ToX1000(
		ctx->config.launch_pitch_target_deg_x10);
}

void flight_stabilizer_start_auto(flight_stabilizer_t *ctx, uint32_t flap_cycle_count,
	int16_t roll_deg_x10, int16_t pitch_deg_x10)
{
    if (ctx == NULL) return;
	flight_stabilizer_reset(ctx, flap_cycle_count);
	ctx->state = FLIGHT_STABILIZER_AUTO;
	ctx->roll_target_deg_x1000 = (int32_t)roll_deg_x10 * 100;
	ctx->pitch_target_deg_x1000 = (int32_t)pitch_deg_x10 * 100;
}

// 恢复态、自动态的增益、限幅、每 5 ms 输出步长均保持原值。
void flight_stabilizer_update(flight_stabilizer_t *ctx, const flight_stabilizer_input_t *input,
	flight_stabilizer_output_t *output)
{
	int16_t roll_measurement;
	int16_t pitch_measurement;
	int16_t gyro_x_measurement;
	int16_t gyro_y_measurement;
	int16_t gyro_z_measurement;
	int16_t roll_target_x10;
	int16_t pitch_target_x10;
	int16_t roll_error;
	int16_t pitch_error;
	int16_t roll_requested;
	int16_t pitch_requested;
	int16_t pitch_angle_requested;
	int16_t pitch_rate_requested;
	int16_t yaw_requested = 0;
	int16_t auxiliary_requested;
	int16_t remaining;
	int16_t output_limit;
	int16_t turn_output_step;
	int16_t pitch_output_step;
	int32_t target_step;

	if ((ctx == NULL) || (input == NULL) || (output == NULL))
	{
		return;
	}

	if (ctx->state == FLIGHT_STABILIZER_MANUAL)
	{
		output->turn_us = 0;
		output->pitch_us = 0;
		output->state = ctx->state;
		return;
	}

	Fc_UpdateCycleAverage(ctx, input);

	if (ctx->state == FLIGHT_STABILIZER_AUTO)
	{
		target_step = FC_ROLL_TARGET_RATE_DEG_X1000_S * input->dt_ms / 1000;
		ctx->roll_target_deg_x1000 = Fc_RampS32(ctx->roll_target_deg_x1000,
			Fc_TargetDegX10ToX1000(ctx->config.auto_roll_target_deg_x10), target_step);
		target_step = FC_PITCH_TARGET_RATE_DEG_X1000_S * input->dt_ms / 1000;
		ctx->pitch_target_deg_x1000 = Fc_RampS32(ctx->pitch_target_deg_x1000,
			Fc_TargetDegX10ToX1000((int32_t)ctx->config.auto_pitch_target_deg_x10 +
				input->pitch_target_deg_x10), target_step);
	}
	else if (ctx->state == FLIGHT_STABILIZER_RECOVERY)
	{
		ctx->roll_target_deg_x1000 = Fc_TargetDegX10ToX1000(
			ctx->config.launch_roll_target_deg_x10);
		ctx->pitch_target_deg_x1000 = Fc_TargetDegX10ToX1000(
			ctx->config.launch_pitch_target_deg_x10);
	}
	else
	{
		ctx->roll_target_deg_x1000 = 0;
		ctx->pitch_target_deg_x1000 = 0;
	}

	roll_target_x10 = (int16_t)(ctx->roll_target_deg_x1000 / 100);
	pitch_target_x10 = (int16_t)(ctx->pitch_target_deg_x1000 / 100);
	if (ctx->average_valid != 0U)
	{
		roll_measurement = ctx->roll_average_deg_x10;
		pitch_measurement = ctx->pitch_average_deg_x10;
		gyro_x_measurement = ctx->gyro_x_average_dps_x10;
		gyro_y_measurement = ctx->gyro_y_average_dps_x10;
		gyro_z_measurement = ctx->gyro_z_average_dps_x10;
	}
	else
	{
		roll_measurement = input->roll_deg_x10;
		pitch_measurement = input->pitch_deg_x10;
		gyro_x_measurement = input->gyro_x_dps_x10;
		gyro_y_measurement = input->gyro_y_dps_x10;
		gyro_z_measurement = input->gyro_z_dps_x10;
	}
	if (ctx->state == FLIGHT_STABILIZER_RECOVERY)
	{
		gyro_x_measurement = input->gyro_x_dps_x10;
		gyro_y_measurement = input->gyro_y_dps_x10;
	}

	roll_error = Fc_WrapAngleErrorDegX10((int32_t)roll_measurement - roll_target_x10);
	pitch_error = Fc_WrapAngleErrorDegX10((int32_t)pitch_measurement - pitch_target_x10);
	Fc_UpdatePitchEmergency(ctx, pitch_error, input->flap_cycle_count);
	if (ctx->state == FLIGHT_STABILIZER_AUTO)
	{
		roll_error = Fc_RemoveDeadband(roll_error, FC_ANGLE_DEADBAND_DEG_X10);
		pitch_error = Fc_RemoveDeadband(pitch_error, FC_ANGLE_DEADBAND_DEG_X10);
	}

	roll_requested = (int16_t)(Fc_ApplyGainX100(ctx->config.roll_angle_kp_x100, roll_error) +
		Fc_ApplyGainX100(ctx->config.roll_rate_kd_x100, gyro_x_measurement));
	pitch_angle_requested = Fc_ApplyGainX100(ctx->config.pitch_angle_kp_x100, pitch_error);
	pitch_rate_requested = Fc_ApplyGainX100(ctx->config.pitch_rate_kd_x100, gyro_y_measurement);
	pitch_requested = (int16_t)(pitch_angle_requested + pitch_rate_requested);

	if (ctx->state == FLIGHT_STABILIZER_AUTO)
	{
		if (ctx->pitch_emergency_active != 0U)
		{
			pitch_requested = (int16_t)(
				ctx->pitch_emergency_direction * FC_PITCH_EMERGENCY_OUTPUT_US +
				pitch_rate_requested);
		}
		else
		{
			pitch_angle_requested = Fc_ClampS16(pitch_angle_requested,
				-FC_NORMAL_PITCH_ANGLE_LIMIT_US, FC_NORMAL_PITCH_ANGLE_LIMIT_US);
			pitch_requested = (int16_t)(pitch_angle_requested + pitch_rate_requested);
		}
		roll_requested = (int16_t)(roll_requested + Fc_ApplyGainX100(ctx->config.roll_rate_kd_x100,
			Fc_GetFastRateExcess(input->gyro_x_dps_x10,
				ctx->config.roll_fast_rate_threshold_dps_x10)));
		pitch_requested = (int16_t)(pitch_requested + Fc_ApplyGainX100(ctx->config.pitch_rate_kd_x100,
			Fc_GetFastRateExcess(input->gyro_y_dps_x10,
				ctx->config.pitch_fast_rate_threshold_dps_x10)));

		if ((input->pilot_turn_active == 0U) &&
			(Fc_AbsS16(roll_target_x10) <= FC_YAW_ENABLE_TARGET_DEG_X10) &&
			(Fc_AbsS16(roll_measurement) <= FC_YAW_ENABLE_ROLL_DEG_X10))
		{
			gyro_z_measurement = Fc_RemoveDeadband(gyro_z_measurement,
				FC_YAW_RATE_DEADBAND_DPS_X10);
			yaw_requested = (int16_t)-Fc_ApplyGainX100(ctx->config.yaw_rate_kp_x100,
				gyro_z_measurement);
		}

		output_limit = FC_NORMAL_OUTPUT_LIMIT_US;
		turn_output_step = FC_NORMAL_OUTPUT_STEP_US;
		pitch_output_step = FC_NORMAL_OUTPUT_STEP_US;
		roll_requested = Fc_ClampS16(roll_requested, -output_limit, output_limit);
		remaining = (int16_t)(output_limit - Fc_AbsS16(roll_requested));
		auxiliary_requested = Fc_ClampS16(yaw_requested, -remaining, remaining);
		roll_requested = (int16_t)(roll_requested + auxiliary_requested);
		if (ctx->pitch_emergency_active != 0U)
		{
			pitch_requested = Fc_ClampS16(pitch_requested,
				-FC_PITCH_EMERGENCY_OUTPUT_US, FC_PITCH_EMERGENCY_OUTPUT_US);
			pitch_output_step = FC_PITCH_EMERGENCY_OUTPUT_STEP_US;
		}
		else
		{
			pitch_requested = Fc_ClampS16(pitch_requested, -output_limit, output_limit);
		}
	}
	else
	{
		turn_output_step = FC_RECOVERY_OUTPUT_STEP_US;
		pitch_output_step = FC_RECOVERY_OUTPUT_STEP_US;
		roll_requested = Fc_ClampS16(roll_requested,
			-FC_RECOVERY_ROLL_LIMIT_US, FC_RECOVERY_ROLL_LIMIT_US);
		if (ctx->pitch_emergency_active != 0U)
		{
			pitch_requested = (int16_t)(
				ctx->pitch_emergency_direction * FC_PITCH_EMERGENCY_OUTPUT_US +
				pitch_rate_requested);
			pitch_requested = Fc_ClampS16(pitch_requested,
				-FC_PITCH_EMERGENCY_OUTPUT_US, FC_PITCH_EMERGENCY_OUTPUT_US);
			pitch_output_step = FC_PITCH_EMERGENCY_OUTPUT_STEP_US;
		}
		else
		{
			pitch_requested = Fc_ClampS16(pitch_requested,
				-FC_RECOVERY_PITCH_LIMIT_US, FC_RECOVERY_PITCH_LIMIT_US);
		}
	}

	ctx->turn_output_us = Fc_RampS16(ctx->turn_output_us, roll_requested,
		turn_output_step);
	ctx->pitch_output_us = Fc_RampS16(ctx->pitch_output_us, pitch_requested,
		pitch_output_step);
	output->turn_us = ctx->turn_output_us;
	output->pitch_us = ctx->pitch_output_us;
	output->state = ctx->state;
}

flight_stabilizer_state_t flight_stabilizer_get_state(const flight_stabilizer_t *ctx)
{
	return ctx != NULL ? ctx->state : FLIGHT_STABILIZER_MANUAL;
}
