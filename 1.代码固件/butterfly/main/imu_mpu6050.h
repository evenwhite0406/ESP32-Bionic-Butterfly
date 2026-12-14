#pragma once

#include <stdint.h>

#include "esp_err.h"

typedef struct {
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t temperature;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
} imu_mpu6050_sample_t;

esp_err_t imu_mpu6050_init(uint8_t *who_am_i);
esp_err_t imu_mpu6050_read(imu_mpu6050_sample_t *sample);
