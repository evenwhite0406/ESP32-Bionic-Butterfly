#pragma once

#include <stdbool.h>
#include <stdint.h>

// 曲线数据使用 FireWater 文本帧，可与现有串口日志共用控制台。
void vofa_telemetry_set_enabled(bool enabled);
bool vofa_telemetry_is_enabled(void);
// 由主循环在运动目标更新后调用；每 50 毫秒最多输出一帧，不补发积压帧。
void vofa_telemetry_update(uint32_t now_ms, int battery_mv, bool battery_valid);
