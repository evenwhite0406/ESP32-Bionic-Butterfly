#include "imu_calibration.h"

#include <string.h>

#define IMU_ACCEL_NORM_MIN_RAW 14000
#define IMU_ACCEL_NORM_MAX_RAW 19000
#define IMU_ACCEL_SPREAD_MAX_RAW 1200
#define IMU_GYRO_ABS_MAX_RAW 1500
#define IMU_GYRO_SPREAD_MAX_RAW 650

static int32_t abs_raw(int16_t value)
{
    return value < 0 ? -(int32_t)value : value;
}

static void clear_window(imu_calibration_t *calibration)
{
    calibration->sample_count = 0;
    memset(calibration->gyro_sum, 0, sizeof(calibration->gyro_sum));
}

void imu_calibration_init(imu_calibration_t *calibration)
{
    if (calibration != NULL) {
        memset(calibration, 0, sizeof(*calibration));
    }
}

bool imu_calibration_add_sample(imu_calibration_t *calibration,
                                const imu_mpu6050_sample_t *sample)
{
    if (calibration == NULL || sample == NULL || calibration->ready) {
        return false;
    }

    const int16_t accel[3] = {sample->accel_x, sample->accel_y, sample->accel_z};
    const int16_t gyro[3] = {sample->gyro_x, sample->gyro_y, sample->gyro_z};
    const int64_t accel_norm_squared = (int64_t)accel[0] * accel[0]
                                        + (int64_t)accel[1] * accel[1]
                                        + (int64_t)accel[2] * accel[2];
    bool moving = accel_norm_squared < (int64_t)IMU_ACCEL_NORM_MIN_RAW * IMU_ACCEL_NORM_MIN_RAW
                  || accel_norm_squared > (int64_t)IMU_ACCEL_NORM_MAX_RAW * IMU_ACCEL_NORM_MAX_RAW;

    for (int axis = 0; axis < 3; ++axis) {
        if (abs_raw(gyro[axis]) > IMU_GYRO_ABS_MAX_RAW) {
            moving = true;
        }
    }
    if (moving) {
        if (calibration->sample_count > 0) {
            calibration->restart_count++;
        }
        clear_window(calibration);
        return false;
    }

    if (calibration->sample_count == 0) {
        for (int axis = 0; axis < 3; ++axis) {
            calibration->accel_min[axis] = accel[axis];
            calibration->accel_max[axis] = accel[axis];
            calibration->gyro_min[axis] = gyro[axis];
            calibration->gyro_max[axis] = gyro[axis];
        }
    }

    for (int axis = 0; axis < 3; ++axis) {
        if (accel[axis] < calibration->accel_min[axis]) {
            calibration->accel_min[axis] = accel[axis];
        }
        if (accel[axis] > calibration->accel_max[axis]) {
            calibration->accel_max[axis] = accel[axis];
        }
        if (gyro[axis] < calibration->gyro_min[axis]) {
            calibration->gyro_min[axis] = gyro[axis];
        }
        if (gyro[axis] > calibration->gyro_max[axis]) {
            calibration->gyro_max[axis] = gyro[axis];
        }
        if ((int32_t)calibration->accel_max[axis] - calibration->accel_min[axis]
                > IMU_ACCEL_SPREAD_MAX_RAW
            || (int32_t)calibration->gyro_max[axis] - calibration->gyro_min[axis]
                > IMU_GYRO_SPREAD_MAX_RAW) {
            calibration->restart_count++;
            clear_window(calibration);
            return false;
        }
        calibration->gyro_sum[axis] += gyro[axis];
    }

    calibration->sample_count++;
    if (calibration->sample_count < IMU_CALIBRATION_REQUIRED_SAMPLES) {
        return false;
    }

    // 零偏只在完整静止窗口结束后写入，飞行期间不会自动追踪姿态变化。
    calibration->bias.x = (int32_t)(calibration->gyro_sum[0] / IMU_CALIBRATION_REQUIRED_SAMPLES);
    calibration->bias.y = (int32_t)(calibration->gyro_sum[1] / IMU_CALIBRATION_REQUIRED_SAMPLES);
    calibration->bias.z = (int32_t)(calibration->gyro_sum[2] / IMU_CALIBRATION_REQUIRED_SAMPLES);
    calibration->ready = true;
    return true;
}
