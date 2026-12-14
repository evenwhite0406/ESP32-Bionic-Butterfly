#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "imu_mpu6050.h"

#define IMU_CALIBRATION_REQUIRED_SAMPLES 200U

typedef struct {
    int32_t x;
    int32_t y;
    int32_t z;
} imu_gyro_bias_t;

typedef struct {
    uint16_t sample_count;
    uint32_t restart_count;
    int64_t gyro_sum[3];
    int16_t accel_min[3];
    int16_t accel_max[3];
    int16_t gyro_min[3];
    int16_t gyro_max[3];
    imu_gyro_bias_t bias;
    bool ready;
} imu_calibration_t;

void imu_calibration_init(imu_calibration_t *calibration);
bool imu_calibration_add_sample(imu_calibration_t *calibration,
                                const imu_mpu6050_sample_t *sample);
