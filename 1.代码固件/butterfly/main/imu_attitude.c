#include "imu_attitude.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define IMU_DEG_TO_RAD 0.01745329252f
#define IMU_RAD_TO_DEG 57.2957795f

static void quaternion_from_accel(imu_attitude_t *attitude)
{
    const float ax = attitude->accel_g[0];
    const float ay = attitude->accel_g[1];
    const float az = attitude->accel_g[2];
    const float half_roll = atan2f(ay, az) * 0.5f;
    const float half_pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * 0.5f;
    const float cr = cosf(half_roll);
    const float sr = sinf(half_roll);
    const float cp = cosf(half_pitch);
    const float sp = sinf(half_pitch);
    attitude->q[0] = cr * cp;
    attitude->q[1] = sr * cp;
    attitude->q[2] = cr * sp;
    attitude->q[3] = -sr * sp;
    attitude->attitude_ready = true;
}

static bool mahony_update(imu_attitude_t *attitude, float dt_s)
{
    float ax = attitude->accel_g[0];
    float ay = attitude->accel_g[1];
    float az = attitude->accel_g[2];
    float gx = attitude->gyro_dps[0] * IMU_DEG_TO_RAD;
    float gy = attitude->gyro_dps[1] * IMU_DEG_TO_RAD;
    float gz = attitude->gyro_dps[2] * IMU_DEG_TO_RAD;
    float *q = attitude->q;
    float norm = sqrtf(ax * ax + ay * ay + az * az);

    // 初始化要求重力读数可信；飞行中的非重力加速度只暂停校正，仍积分陀螺。
    if (!attitude->attitude_ready) {
        if (norm < IMU_ATTITUDE_ACCEL_MIN_G || norm > IMU_ATTITUDE_ACCEL_MAX_G) {
            return false;
        }
        quaternion_from_accel(attitude);
    }
    if (norm >= IMU_ATTITUDE_ACCEL_MIN_G && norm <= IMU_ATTITUDE_ACCEL_MAX_G) {
        ax /= norm;
        ay /= norm;
        az /= norm;
        const float half_vx = q[1] * q[3] - q[0] * q[2];
        const float half_vy = q[0] * q[1] + q[2] * q[3];
        const float half_vz = q[0] * q[0] - 0.5f + q[3] * q[3];
        const float half_error[3] = {
            ay * half_vz - az * half_vy,
            az * half_vx - ax * half_vz,
            ax * half_vy - ay * half_vx,
        };
        float *gyro[3] = {&gx, &gy, &gz};
        for (int axis = 0; axis < 3; ++axis) {
            if (IMU_ATTITUDE_MAHONY_TWO_KI > 0.0f) {
                attitude->integral[axis] += IMU_ATTITUDE_MAHONY_TWO_KI
                                             * half_error[axis] * dt_s;
                *gyro[axis] += attitude->integral[axis];
            } else {
                attitude->integral[axis] = 0.0f;
            }
            *gyro[axis] += IMU_ATTITUDE_MAHONY_TWO_KP * half_error[axis];
        }
    }
    gx *= 0.5f * dt_s;
    gy *= 0.5f * dt_s;
    gz *= 0.5f * dt_s;
    const float old_w = q[0];
    const float old_x = q[1];
    const float old_y = q[2];
    const float old_z = q[3];
    q[0] += -old_x * gx - old_y * gy - old_z * gz;
    q[1] += old_w * gx + old_y * gz - old_z * gy;
    q[2] += old_w * gy - old_x * gz + old_z * gx;
    q[3] += old_w * gz + old_x * gy - old_y * gx;
    norm = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    if (!isfinite(norm) || norm <= 0.0f) {
        return false;
    }
    for (int index = 0; index < 4; ++index) {
        q[index] /= norm;
    }
    return true;
}

void imu_attitude_init(imu_attitude_t *attitude)
{
    if (attitude != NULL) {
        memset(attitude, 0, sizeof(*attitude));
        attitude->q[0] = 1.0f;
    }
}

bool imu_attitude_update(imu_attitude_t *attitude, const float accel_g[3],
                         const float gyro_dps[3], float dt_s,
                         imu_attitude_output_t *output)
{
    if (output != NULL) {
        output->valid = false;
    }
    if (attitude == NULL || accel_g == NULL || gyro_dps == NULL || output == NULL
        || !isfinite(dt_s) || dt_s < IMU_ATTITUDE_MIN_DT_S || dt_s > IMU_ATTITUDE_MAX_DT_S) {
        return false;
    }
    for (int axis = 0; axis < 3; ++axis) {
        if (!isfinite(accel_g[axis]) || !isfinite(gyro_dps[axis])) {
            return false;
        }
    }
    for (int axis = 0; axis < 3; ++axis) {
        if (!attitude->filters_ready) {
            attitude->accel_g[axis] = accel_g[axis];
            attitude->gyro_dps[axis] = gyro_dps[axis];
        } else {
            attitude->accel_g[axis] = (attitude->accel_g[axis]
                * IMU_ATTITUDE_FILTER_OLD_WEIGHT + accel_g[axis]) / IMU_ATTITUDE_FILTER_TOTAL_WEIGHT;
            attitude->gyro_dps[axis] = (attitude->gyro_dps[axis]
                * IMU_ATTITUDE_FILTER_OLD_WEIGHT + gyro_dps[axis]) / IMU_ATTITUDE_FILTER_TOTAL_WEIGHT;
        }
    }
    attitude->filters_ready = true;
    // 短暂漏采后按真实间隔积分；滤波只更新一次，积分小步保持原算法数值范围。
    const unsigned steps = (unsigned)ceilf(dt_s / IMU_ATTITUDE_MAX_INTEGRATION_STEP_S);
    for (unsigned step = 0; step < steps; ++step) {
        if (!mahony_update(attitude, dt_s / steps)) {
            return false;
        }
    }
    const float *q = attitude->q;
    const float roll = atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]),
                              1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2]));
    float sin_pitch = 2.0f * (q[0] * q[2] - q[3] * q[1]);
    sin_pitch = fminf(1.0f, fmaxf(-1.0f, sin_pitch));
    const float pitch = asinf(sin_pitch);
    const float yaw = atan2f(2.0f * (q[0] * q[3] + q[1] * q[2]),
                             1.0f - 2.0f * (q[2] * q[2] + q[3] * q[3]));
    // 六面实测：前端抬起 ax 为正、左侧抬起 ay 为正、正面朝上 az 为正。
    // 不沿用另一块 PCB 的 X/Y 交换；俯仰角与俯仰角速度一起反号。
    output->roll_deg = roll * IMU_RAD_TO_DEG;
    output->pitch_deg = -pitch * IMU_RAD_TO_DEG;
    output->yaw_deg = yaw * IMU_RAD_TO_DEG;
    output->roll_rate_dps = attitude->gyro_dps[0];
    output->pitch_rate_dps = -attitude->gyro_dps[1];
    output->yaw_rate_dps = attitude->gyro_dps[2];
    output->valid = true;
    return true;
}
