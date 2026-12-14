#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "flight_pid.h"
#include "flight_stabilizer.h"
#include "imu_attitude.h"
#include "PID.h"
#include "FlightControl.h"
#include "Imu.h"
#include "LSM6DSO.h"

#define CHECK(expression) do { if (!(expression)) return __LINE__; } while (0)

// 参考算法仅由测试提供传感器读数，不接入任何硬件。
static LSM6DSO_Data_t reference_sample;
uint8_t LSM6DSO_Init(void) { return 0; }
uint8_t LSM6DSO_ReadAllData(LSM6DSO_Data_t *sample)
{
    *sample = reference_sample;
    return 0;
}
void Delay_ms(uint32_t milliseconds) { (void)milliseconds; }

int test_pid_reference_parity(void)
{
    const int32_t gains[][3] = {{50, 0, 0}, {120, 350, 5}, {0, 1000, 200}, {1000, 0, 1000}};
    for (unsigned scenario = 0; scenario < sizeof(gains) / sizeof(gains[0]); ++scenario) {
        flight_pid_config_t config = {gains[scenario][0], gains[scenario][1],
            gains[scenario][2], -20, 20, -120, 120};
        PID_Config_t original = {config.kp_x1000, config.ki_x1000, config.kd_x1000,
            config.output_min, config.output_max, config.integral_min, config.integral_max};
        flight_pid_t migrated = {.initialized = false};
        PID_t reference = {.initialized = 0};
        CHECK(flight_pid_init(&migrated, &config));
        CHECK(PID_Init(&reference, &original));
        for (int index = 0; index < 1000; ++index) {
            const int32_t setpoint = index < 250 ? 100 : (index < 500 ? -100 : 0);
            const int32_t measurement = ((index * 173) % 3001) - 1500;
            const uint16_t dt = (uint16_t)(1 + index % 20);
            CHECK(flight_pid_update(&migrated, setpoint, measurement, dt)
                == PID_Update(&reference, setpoint, measurement, dt));
            CHECK(migrated.integral_term_x1000 == reference.integral_term_x1000);
        }
        flight_pid_reset(&migrated);
        PID_Reset(&reference);
        CHECK(flight_pid_update(&migrated, 0, 90, 5) == PID_Update(&reference, 0, 90, 5));
        CHECK(flight_pid_update(&migrated, 0, 90, 0) == 0);
    }
    return 0;
}

int test_pid_invalid_config(void)
{
    flight_pid_t pid = {.initialized = false};
    flight_pid_config_t config = {50, 0, 0, -20, 20, -120, 120};
    CHECK(!flight_pid_init(NULL, &config));
    CHECK(!flight_pid_init(&pid, NULL));
    config.kp_x1000 = -1;
    CHECK(!flight_pid_init(&pid, &config));
    config.kp_x1000 = 1000001;
    CHECK(!flight_pid_init(&pid, &config));
    config.kp_x1000 = 50;
    config.output_min = 20;
    CHECK(!flight_pid_init(&pid, &config));
    CHECK(flight_pid_update(&pid, 0, 1, 5) == 0);
    return 0;
}

int test_attitude_six_faces(void)
{
    const float samples[][3] = {{0, 0, 1}, {0, 0, -1}, {0, 1, 0},
        {0, -1, 0}, {1, 0, 0}, {-1, 0, 0}};
    const float gyro[3] = {0, 0, 0};
    for (int index = 0; index < 6; ++index) {
        imu_attitude_t attitude;
        imu_attitude_output_t output = {.valid = false};
        imu_attitude_init(&attitude);
        CHECK(imu_attitude_update(&attitude, samples[index], gyro, 0.005f, &output));
        CHECK(output.valid);
        CHECK(isfinite(output.roll_deg) && isfinite(output.pitch_deg) && isfinite(output.yaw_deg));
        if (index == 0) CHECK(fabsf(output.roll_deg) < 0.1f && fabsf(output.pitch_deg) < 0.1f);
        if (index == 1) CHECK(fabsf(fabsf(output.roll_deg) - 180.0f) < 0.1f);
        if (index == 2) CHECK(fabsf(output.roll_deg - 90.0f) < 0.1f);
        if (index == 3) CHECK(fabsf(output.roll_deg + 90.0f) < 0.1f);
        if (index == 4) CHECK(fabsf(output.pitch_deg - 90.0f) < 0.1f);
        if (index == 5) CHECK(fabsf(output.pitch_deg + 90.0f) < 0.1f);
    }
    return 0;
}

int test_attitude_invalid_inputs(void)
{
    imu_attitude_t attitude;
    imu_attitude_output_t output = {.valid = false};
    float accel[3] = {0, 0, 1};
    float gyro[3] = {0, 0, 0};
    imu_attitude_init(&attitude);
    CHECK(!imu_attitude_update(&attitude, accel, gyro, 0, &output));
    CHECK(!output.valid);
    CHECK(!imu_attitude_update(&attitude, accel, gyro, IMU_ATTITUDE_MAX_DT_S + 0.001f, &output));
    accel[0] = NAN;
    CHECK(!imu_attitude_update(&attitude, accel, gyro, 0.005f, &output));
    accel[0] = 0;
    gyro[1] = INFINITY;
    CHECK(!imu_attitude_update(&attitude, accel, gyro, 0.005f, &output));
    gyro[1] = 0;
    accel[2] = 2;
    CHECK(!imu_attitude_update(&attitude, accel, gyro, 0.005f, &output));
    CHECK(!attitude.attitude_ready);
    return 0;
}

static float angle_distance(float left, float right)
{
    float difference = left - right;
    while (difference > 180.0f) difference -= 360.0f;
    while (difference < -180.0f) difference += 360.0f;
    return fabsf(difference);
}

int test_attitude_short_gap_uses_real_dt(void)
{
    imu_attitude_t attitude;
    imu_attitude_output_t output = {.valid = false};
    const float accel[3] = {0, 0, 1};
    const float zero_gyro[3] = {0, 0, 0};
    const float gyro[3] = {0, 0, 80};
    imu_attitude_init(&attitude);
    CHECK(imu_attitude_update(&attitude, accel, zero_gyro, 0.005f, &output));
    CHECK(imu_attitude_update(&attitude, accel, gyro, IMU_ATTITUDE_MAX_DT_S, &output));
    // 50 ms 漏采恢复：只进行一次 7/8 滤波，得到 10 度/秒，真实积分约 0.5 度。
    CHECK(fabsf(output.yaw_rate_dps - 10.0f) < 0.001f);
    CHECK(fabsf(output.yaw_deg - 0.5f) < 0.01f);
    CHECK(!imu_attitude_update(&attitude, accel, gyro, IMU_ATTITUDE_MAX_DT_S + 0.001f, &output));
    CHECK(!output.valid);
    return 0;
}

int test_attitude_reference_parity(void)
{
    imu_attitude_t migrated;
    imu_attitude_output_t output = {.valid = false};
    imu_attitude_init(&migrated);
    Imu_ResetAttitude();
    for (int index = 0; index < 2500; ++index) {
        const float position = (float)index * 0.007f;
        reference_sample.accel_x = (int16_t)(sinf(position) * 4000.0f);
        reference_sample.accel_y = (int16_t)(cosf(position) * 3000.0f);
        reference_sample.accel_z = 15500;
        reference_sample.gyro_x = (int16_t)(cosf(position) * 100.0f);
        reference_sample.gyro_y = (int16_t)(sinf(position) * 80.0f);
        reference_sample.gyro_z = (int16_t)((index % 160) - 80);
        const float accel[3] = {reference_sample.accel_x / 16384.0f,
            reference_sample.accel_y / 16384.0f, reference_sample.accel_z / 16384.0f};
        const float gyro[3] = {reference_sample.gyro_x * 0.070f,
            reference_sample.gyro_y * 0.070f, reference_sample.gyro_z * 0.070f};
        const uint32_t dt_us = index % 2 ? 10000 : 5000;
        CHECK(Imu_Update(dt_us) == 0);
        CHECK(imu_attitude_update(&migrated, accel, gyro, dt_us * 0.000001f, &output));
        // 原板的欧拉输出交换 X/Y；这里只比较交换前的同一数学姿态。
        CHECK(angle_distance(output.roll_deg, imu_pitch_deg_x10 / 10.0f) < 0.06f);
        CHECK(angle_distance(output.pitch_deg, -imu_roll_deg_x10 / 10.0f) < 0.06f);
        CHECK(angle_distance(output.yaw_deg, imu_yaw_deg_x10 / 10.0f) < 0.06f);
        CHECK(fabsf(output.roll_rate_dps - imu_gyro_y_dps_x10 / 10.0f) < 0.06f);
        CHECK(fabsf(output.pitch_rate_dps + imu_gyro_x_dps_x10 / 10.0f) < 0.06f);
        CHECK(fabsf(output.yaw_rate_dps - imu_gyro_z_dps_x10 / 10.0f) < 0.06f);
    }
    return 0;
}

int test_stabilizer_reference_parity(void)
{
    flight_stabilizer_t migrated;
    flight_stabilizer_output_t result = {0};
    FlightControl_Output_t original_result = {0};
    for (int mode = 0; mode < 3; ++mode) {
        flight_stabilizer_init(&migrated, 0);
        FlightControl_Init(0);
        if (mode == 1) {
            flight_stabilizer_start_recovery(&migrated, 0);
            FlightControl_StartRecovery(0);
        } else if (mode == 2) {
            flight_stabilizer_start_auto(&migrated, 0, 350, -220);
            FlightControl_StartAuto(0, 350, -220);
        }
        for (int index = 0; index < 2500; ++index) {
            flight_stabilizer_input_t input = {
                .pilot_turn_active = (index % 91) < 22,
                .pitch_target_deg_x10 = (int16_t)((index % 201) - 100),
                .roll_deg_x10 = (int16_t)(sinf(index * 0.021f) * (index < 1500 ? 1750.0f : 40.0f)),
                .pitch_deg_x10 = index < 500 ? 710 : (index < 900 ? 400 : (index < 1200 ? -720 : 20)),
                .gyro_x_dps_x10 = (int16_t)((index * 173) % 3200 - 1600),
                .gyro_y_dps_x10 = (int16_t)((index * 137) % 2800 - 1400),
                .gyro_z_dps_x10 = (int16_t)((index * 73) % 400 - 200),
                .flap_cycle_count = (uint32_t)index / 80,
                .dt_ms = 5,
            };
            FlightControl_Input_t original = {
                input.pilot_turn_active, input.pitch_target_deg_x10,
                input.roll_deg_x10, input.pitch_deg_x10,
                input.gyro_x_dps_x10, input.gyro_y_dps_x10,
                input.gyro_z_dps_x10, input.flap_cycle_count, input.dt_ms,
            };
            flight_stabilizer_update(&migrated, &input, &result);
            FlightControl_Update(&original, &original_result);
            CHECK(result.turn_us == original_result.turn_us);
            CHECK(result.pitch_us == original_result.pitch_us);
            CHECK((int)result.state == (int)original_result.state);
            CHECK(migrated.pitch_emergency_active == (fc_pitch_emergency_active != 0));
            CHECK(migrated.pitch_emergency_direction == fc_pitch_emergency_direction);
        }
    }
    return 0;
}

int test_stabilizer_recovery_and_emergency(void)
{
    flight_stabilizer_t controller;
    flight_stabilizer_output_t output = {0};
    flight_stabilizer_input_t input = {.dt_ms = 5};
    flight_stabilizer_init(&controller, 0);
    flight_stabilizer_start_recovery(&controller, 0);
    for (int index = 0; index < 61; ++index) {
        input.flap_cycle_count = (uint32_t)index / 20;
        flight_stabilizer_update(&controller, &input, &output);
    }
    CHECK(output.state == FLIGHT_STABILIZER_AUTO);
    flight_stabilizer_start_auto(&controller, 0, 0, 0);
    input.pitch_deg_x10 = 700;
    input.flap_cycle_count = 0;
    flight_stabilizer_update(&controller, &input, &output);
    CHECK(controller.pitch_emergency_active);
    CHECK(output.pitch_us == 4);
    for (int index = 0; index < 60; ++index) flight_stabilizer_update(&controller, &input, &output);
    CHECK(output.pitch_us == 60);
    input.flap_cycle_count = 4;
    flight_stabilizer_update(&controller, &input, &output);
    CHECK(!controller.pitch_emergency_active && controller.pitch_emergency_lockout);
    flight_stabilizer_update(&controller, &input, &output);
    CHECK(!controller.pitch_emergency_active);
    // 使用新实例避开完整周期均值滞后，核对误差回到30度解除锁定。
    flight_stabilizer_start_auto(&controller, 0, 0, 0);
    controller.pitch_emergency_lockout = true;
    input.pitch_deg_x10 = 300;
    input.flap_cycle_count = 0;
    flight_stabilizer_update(&controller, &input, &output);
    CHECK(!controller.pitch_emergency_lockout);
    flight_stabilizer_reset(&controller, 0);
    flight_stabilizer_update(&controller, &input, &output);
    CHECK(output.turn_us == 0 && output.pitch_us == 0 && output.state == FLIGHT_STABILIZER_MANUAL);
    return 0;
}
