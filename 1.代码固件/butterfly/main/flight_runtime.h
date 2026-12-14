#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "imu_calibration.h"

// 正式模式唯一的最终 PWM 控制来源；所有接口只由主循环串行调用。
esp_err_t flight_runtime_init(uint32_t now_ms);
void flight_runtime_feed_imu(const imu_mpu6050_sample_t *sample,
                              const imu_calibration_t *calibration, int64_t now_us);
void flight_runtime_invalidate_imu(void);
// 单次漏采保留已标定零偏及最近姿态；连续失败或数据过期才判为失效。
bool flight_runtime_note_imu_failure(uint32_t now_ms);
// 在传感器读取前先处理停止，避免已收到的 STOP 等待本轮 I/O。
void flight_runtime_service_stop(uint32_t now_ms);
void flight_runtime_update(uint32_t now_ms, bool physical_ready, const char *physical_fault);
bool flight_runtime_is_armed(void);
bool flight_runtime_is_active(void);
bool flight_runtime_has_driver_fault(void);
