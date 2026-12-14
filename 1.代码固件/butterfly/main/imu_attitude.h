#pragma once

#include <stdbool.h>
#include "flight_params.h"

typedef struct {
    float accel_g[3];
    float gyro_dps[3];
    float q[4];
    float integral[3];
    bool filters_ready;
    bool attitude_ready;
} imu_attitude_t;

typedef struct {
    // 机身 X 朝前、Y 朝左、Z 朝上；横滚正值左侧抬起，俯仰正值前端抬起。
    // 偏航正值向左、负值向右；六轴系统的偏航仅为相对角，长期会漂移。
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float roll_rate_dps;
    float pitch_rate_dps;
    float yaw_rate_dps;
    bool valid;
} imu_attitude_output_t;

void imu_attitude_init(imu_attitude_t *attitude);
// 角速度必须先扣除既有静止标定零偏；只对新样本调用，异常输入返回 false。
bool imu_attitude_update(imu_attitude_t *attitude, const float accel_g[3],
                         const float gyro_dps[3], float dt_s,
                         imu_attitude_output_t *output);
