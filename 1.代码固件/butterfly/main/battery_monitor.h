#pragma once

#include <stdbool.h>

#include "esp_err.h"

typedef struct {
    int adc_raw;
    int adc_mv;
    int battery_mv;
} battery_sample_t;

esp_err_t battery_monitor_init(void);
esp_err_t battery_monitor_read(battery_sample_t *sample);
// 分步采样接口：每次仅做 1 次 ADC 转换，累计满组后输出均值，消除主循环周期尖峰。
esp_err_t battery_monitor_step(battery_sample_t *sample, bool *ready);
