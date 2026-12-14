#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    FLIGHT_STABILIZER_MANUAL = 0,
    FLIGHT_STABILIZER_RECOVERY,
    FLIGHT_STABILIZER_AUTO,
} flight_stabilizer_state_t;

typedef struct {
    bool pilot_turn_active;
    int16_t pitch_target_deg_x10;
    int16_t roll_deg_x10;
    int16_t pitch_deg_x10;
    int16_t gyro_x_dps_x10;
    int16_t gyro_y_dps_x10;
    int16_t gyro_z_dps_x10;
    uint32_t flap_cycle_count;
    uint16_t dt_ms;
} flight_stabilizer_input_t;

typedef struct {
    int16_t turn_us;
    int16_t pitch_us;
    flight_stabilizer_state_t state;
} flight_stabilizer_output_t;

typedef struct {
    int16_t roll_angle_kp_x100;
    int16_t roll_rate_kd_x100;
    int16_t pitch_angle_kp_x100;
    int16_t pitch_rate_kd_x100;
    int16_t yaw_rate_kp_x100;
    int16_t roll_fast_rate_threshold_dps_x10;
    int16_t pitch_fast_rate_threshold_dps_x10;
    int16_t launch_roll_target_deg_x10;
    int16_t launch_pitch_target_deg_x10;
    int16_t auto_roll_target_deg_x10;
    int16_t auto_pitch_target_deg_x10;
} flight_stabilizer_config_t;

typedef struct {
    flight_stabilizer_config_t config;
    flight_stabilizer_state_t state;
    int32_t roll_target_deg_x1000;
    int32_t pitch_target_deg_x1000;
    int16_t turn_output_us;
    int16_t pitch_output_us;
    uint32_t last_flap_cycle_count;
    bool cycle_synchronized;
    bool average_valid;
    uint8_t recovery_stable_cycles;
    uint8_t recovery_elapsed_cycles;
    bool pitch_emergency_active;
    int8_t pitch_emergency_direction;
    bool pitch_emergency_lockout;
    uint32_t pitch_emergency_start_cycle_count;
    float roll_sin_sum;
    float roll_cos_sum;
    int32_t pitch_sum;
    int32_t gyro_x_sum;
    int32_t gyro_y_sum;
    int32_t gyro_z_sum;
    uint16_t sample_count;
    int16_t roll_average_deg_x10;
    int16_t pitch_average_deg_x10;
    int16_t gyro_x_average_dps_x10;
    int16_t gyro_y_average_dps_x10;
    int16_t gyro_z_average_dps_x10;
} flight_stabilizer_t;

// 全部机械补偿输出仍采用微秒；计算与 STM32 FlightControl.c 保持一致。
void flight_stabilizer_init(flight_stabilizer_t *ctx, uint32_t flap_cycle_count);
void flight_stabilizer_reset(flight_stabilizer_t *ctx, uint32_t flap_cycle_count);
void flight_stabilizer_start_recovery(flight_stabilizer_t *ctx, uint32_t flap_cycle_count);
void flight_stabilizer_start_auto(flight_stabilizer_t *ctx, uint32_t flap_cycle_count,
                                  int16_t roll_deg_x10, int16_t pitch_deg_x10);
void flight_stabilizer_update(flight_stabilizer_t *ctx,
                              const flight_stabilizer_input_t *input,
                              flight_stabilizer_output_t *output);
flight_stabilizer_state_t flight_stabilizer_get_state(const flight_stabilizer_t *ctx);
