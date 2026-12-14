#include "flight_pid.h"

#define PID_GAIN_MAX_X1000 1000000

static int64_t PID_ClampS64(int64_t value, int64_t min_value, int64_t max_value)
{
	if (value < min_value)
	{
		return min_value;
	}
	if (value > max_value)
	{
		return max_value;
	}
	return value;
}

static int32_t PID_RoundFromX1000(int64_t value_x1000)
{
	if (value_x1000 >= 0)
	{
		return (int32_t)((value_x1000 + (FLIGHT_PID_GAIN_SCALE / 2)) / FLIGHT_PID_GAIN_SCALE);
	}
	return (int32_t)((value_x1000 - (FLIGHT_PID_GAIN_SCALE / 2)) / FLIGHT_PID_GAIN_SCALE);
}

static uint8_t PID_IsGainValid(int32_t gain_x1000)
{
	return ((gain_x1000 >= 0) && (gain_x1000 <= PID_GAIN_MAX_X1000)) ? 1U : 0U;
}

bool flight_pid_init(flight_pid_t *pid, const flight_pid_config_t *config)
{
	if ((pid == 0) || (config == 0))
	{
		return 0;
	}
	if ((PID_IsGainValid(config->kp_x1000) == 0) ||
		(PID_IsGainValid(config->ki_x1000) == 0) ||
		(PID_IsGainValid(config->kd_x1000) == 0))
	{
		return 0;
	}
	if ((config->output_min >= config->output_max) ||
		(config->integral_min > config->integral_max))
	{
		return 0;
	}

	pid->config = *config;
	pid->initialized = 1;
	flight_pid_reset(pid);
	return 1;
}

void flight_pid_reset(flight_pid_t *pid)
{
	if (pid == 0)
	{
		return;
	}

	pid->integral_term_x1000 = 0;
	pid->previous_measurement = 0;
	pid->has_previous_measurement = 0;
}

int32_t flight_pid_update(flight_pid_t *pid, int32_t setpoint, int32_t measurement, uint16_t dt_ms)
{
	int64_t error;
	int64_t p_x1000;
	int64_t d_x1000 = 0;
	int64_t old_i_x1000;
	int64_t candidate_i_x1000;
	int64_t candidate_output_x1000;
	int64_t output_x1000;
	int64_t output_min_x1000;
	int64_t output_max_x1000;
	int64_t integral_min_x1000;
	int64_t integral_max_x1000;

	if ((pid == 0) || (pid->initialized == 0) || (dt_ms == 0))
	{
		return 0;
	}

	error = (int64_t)setpoint - measurement;
	p_x1000 = (int64_t)pid->config.kp_x1000 * error;

	/* 对测量值求微分，避免目标值跳变产生微分冲击。 */
	if (pid->has_previous_measurement != 0)
	{
		d_x1000 = -(int64_t)pid->config.kd_x1000 *
			((int64_t)measurement - pid->previous_measurement) * 1000 / dt_ms;
	}

	old_i_x1000 = pid->integral_term_x1000;
	candidate_i_x1000 = old_i_x1000 +
		((int64_t)pid->config.ki_x1000 * error * dt_ms / 1000);

	integral_min_x1000 = (int64_t)pid->config.integral_min * FLIGHT_PID_GAIN_SCALE;
	integral_max_x1000 = (int64_t)pid->config.integral_max * FLIGHT_PID_GAIN_SCALE;
	candidate_i_x1000 = PID_ClampS64(candidate_i_x1000,
		integral_min_x1000, integral_max_x1000);

	output_min_x1000 = (int64_t)pid->config.output_min * FLIGHT_PID_GAIN_SCALE;
	output_max_x1000 = (int64_t)pid->config.output_max * FLIGHT_PID_GAIN_SCALE;
	candidate_output_x1000 = p_x1000 + candidate_i_x1000 + d_x1000;

	/* 条件积分：输出饱和时不继续朝饱和方向积累积分。 */
	if (((candidate_output_x1000 > output_max_x1000) &&
		 (candidate_i_x1000 > old_i_x1000)) ||
		((candidate_output_x1000 < output_min_x1000) &&
		 (candidate_i_x1000 < old_i_x1000)))
	{
		candidate_i_x1000 = old_i_x1000;
	}

	pid->integral_term_x1000 = candidate_i_x1000;
	output_x1000 = PID_ClampS64(p_x1000 + candidate_i_x1000 + d_x1000,
		output_min_x1000, output_max_x1000);

	pid->previous_measurement = measurement;
	pid->has_previous_measurement = 1;
	return PID_RoundFromX1000(output_x1000);
}
