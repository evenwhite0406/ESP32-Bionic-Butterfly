#include "sdkconfig.h"

#include "board.h"
#include "battery_monitor.h"
#include "battery_guard.h"
#include "flight_params.h"
#include "flight_runtime.h"
#include "imu_calibration.h"
#include "imu_mpu6050.h"
#include "remote_state.h"
#ifdef CONFIG_BUTTERFLY_ENABLE_SERVO_BENCH
#include "servo_bench.h"
#endif
#ifdef CONFIG_BUTTERFLY_ENABLE_MOTION_CONSOLE
#include "motion_console.h"
#include "vofa_telemetry.h"
#endif
#include "status_led.h"
#include "web_server.h"
#include "wifi_ap.h"

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "butterfly";

#if defined(CONFIG_BUTTERFLY_ENABLE_WEB_FLIGHT) && defined(CONFIG_BUTTERFLY_ENABLE_SERVO_BENCH)
#error "网页飞行与舵机台架不能同时启用"
#endif
#if defined(CONFIG_BUTTERFLY_ENABLE_MOTION_CONSOLE) && (!defined(CONFIG_BUTTERFLY_ENABLE_SERVO_BENCH) || !defined(CONFIG_BUTTERFLY_SERVO_BENCH_CONTROL))
#error "VOFA+ 串口调参只能在空载运动台架模式启用"
#endif
#ifdef CONFIG_BUTTERFLY_ENABLE_WEB_FLIGHT
#define IMU_POLL_INTERVAL_MS FLIGHT_CONTROL_DT_MS
#if (CONFIG_FREERTOS_HZ * FLIGHT_CONTROL_DT_MS) < 1000 || (CONFIG_FREERTOS_HZ * FLIGHT_CONTROL_DT_MS) % 1000 != 0
#error "FreeRTOS 时钟必须能精确表示 5 毫秒飞行控制周期"
#endif
#else
#define IMU_POLL_INTERVAL_MS 10U
#endif
#define IMU_LOG_INTERVAL_MS 500U
#define IMU_STATS_INTERVAL_MS 1000U
#define BATTERY_POLL_INTERVAL_MS 100U
#define BATTERY_LOG_INTERVAL_MS 1000U

void app_main(void)
{
    ESP_ERROR_CHECK(board_init());
    ESP_ERROR_CHECK(status_led_init());
    ESP_ERROR_CHECK(remote_state_init());

    ESP_LOGI(TAG, "ESP32-C3 butterfly flight controller started");
    ESP_LOGI(TAG, "本次启动复位原因码=%d；启动后 PWM 默认关闭，必须重新解锁",
             (int)esp_reset_reason());
#if defined(CONFIG_BUTTERFLY_ENABLE_SERVO_BENCH) && defined(CONFIG_BUTTERFLY_SERVO_BENCH_CONTROL) \
    && !defined(CONFIG_BUTTERFLY_ENABLE_MOTION_CONSOLE)
    // 只有“台架 + CONTROL”才可能启用串口调参；其余构建不提一个根本无法启用的功能。
    ESP_LOGI(TAG, "VOFA+ 串口调参与曲线输出已关闭，保留普通串口日志");
#endif
#ifdef CONFIG_BUTTERFLY_ENABLE_WEB_FLIGHT
    ESP_LOGI(TAG, "网页飞行模式：BOOT 仅停止；H1 左翼 GPIO4，H2 右翼 GPIO5");
    esp_err_t servo_err = flight_runtime_init((uint32_t)(esp_timer_get_time() / 1000));
    if (servo_err != ESP_OK) {
        ESP_LOGE(TAG, "飞行 PWM 初始化失败：%s", esp_err_to_name(servo_err));
    }
#else
    ESP_LOGI(TAG, "两路舵机信号初始为低电平；Wi-Fi 热点与网页服务已暂时停用");
#endif

#ifdef CONFIG_BUTTERFLY_ENABLE_SERVO_BENCH
    ESP_LOGW(TAG, "BOOT 舵机台架模式已启用，请先断开舵机，按所选接口核对信号");
    ESP_LOGI(TAG, "等待连续 %u 次电池读数在 %d～%d mV、IMU 正常且静止标定完成后，方可点按 BOOT",
             BATTERY_GUARD_CONFIRM_SAMPLES, BATTERY_GUARD_MIN_MV, BATTERY_GUARD_MAX_MV);
    esp_err_t servo_err = servo_bench_init();
    if (servo_err != ESP_OK) {
        ESP_LOGE(TAG, "Servo bench initialization failed: %s", esp_err_to_name(servo_err));
        status_led_set_state(STATUS_LED_FAULT, (uint32_t)(esp_timer_get_time() / 1000));
    }
#ifdef CONFIG_BUTTERFLY_ENABLE_MOTION_CONSOLE
    // 初始化失败后不轮询、不发送曲线；BOOT 操作和原有保护继续有效。
    const bool motion_console_ready = servo_err == ESP_OK && motion_console_init() == ESP_OK;
#endif
#endif

    esp_err_t err = battery_monitor_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Battery ADC initialization failed: %s", esp_err_to_name(err));
        status_led_set_state(STATUS_LED_FAULT, (uint32_t)(esp_timer_get_time() / 1000));
    }

    uint8_t imu_id = 0;
    esp_err_t imu_err = imu_mpu6050_init(&imu_id);
    if (imu_err == ESP_OK) {
        ESP_LOGI(TAG, "MPU6050 detected at 0x68; WHO_AM_I=0x%02X", imu_id);
        ESP_LOGI(TAG, "IMU 采样周期 %u ms；保持机体静止，等待陀螺仪零偏标定完成", IMU_POLL_INTERVAL_MS);
    } else if (imu_err == ESP_ERR_INVALID_RESPONSE) {
        ESP_LOGE(TAG, "MPU6050 identity mismatch: WHO_AM_I=0x%02X", imu_id);
        status_led_set_state(STATUS_LED_FAULT, (uint32_t)(esp_timer_get_time() / 1000));
    } else {
        ESP_LOGE(TAG, "MPU6050 initialization failed: %s; WHO_AM_I=0x%02X",
                 esp_err_to_name(imu_err), imu_id);
        status_led_set_state(STATUS_LED_FAULT, (uint32_t)(esp_timer_get_time() / 1000));
    }

    esp_err_t wifi_err = ESP_OK;
#ifdef CONFIG_BUTTERFLY_ENABLE_WEB_FLIGHT
    // 保留既有 SoftAP、HTTP 和 WebSocket 架构；台架固件不启动网络。
    wifi_err = wifi_ap_start();
    if (wifi_err == ESP_OK) {
        wifi_err = web_server_start();
    }
    if (wifi_err != ESP_OK) {
        ESP_LOGE(TAG, "飞控网页启动失败：%s", esp_err_to_name(wifi_err));
    }
#else
    remote_state_publish_flight(false, false, false, false, "DISARMED", "STOP", "台架模式");
#endif

    imu_calibration_t imu_calibration;
    imu_calibration_init(&imu_calibration);
#ifndef CONFIG_BUTTERFLY_ENABLE_WEB_FLIGHT
    uint32_t last_sample_ms = 0;
#endif
    battery_guard_t battery_guard;
    battery_guard_init(&battery_guard);
#ifndef CONFIG_BUTTERFLY_ENABLE_WEB_FLIGHT
    uint32_t last_battery_log_ms = 0;
    uint32_t last_imu_log_ms = 0;
    uint32_t last_imu_stats_ms = (uint32_t)(esp_timer_get_time() / 1000);
    uint32_t imu_success_count = 0;
    uint32_t imu_error_count = 0;
#endif
    bool imu_healthy = imu_err == ESP_OK;
    bool battery_has_sample = false;
    bool battery_read_failed = false;
#ifdef CONFIG_BUTTERFLY_ENABLE_WEB_FLIGHT
    uint32_t last_reported_stop_count = 0;
    bool client_ever_connected = false;
#endif
    int battery_mv = 0;
    uint32_t battery_last_ok_ms = 0;
#ifdef CONFIG_BUTTERFLY_ENABLE_WEB_FLIGHT
    // 控制优先级高于默认网页任务 5，低于网络栈；拖动页面不能持续抢占 5 ms 控制节拍。
    vTaskPrioritySet(NULL, FLIGHT_CONTROL_TASK_PRIORITY);
#endif
    TickType_t last_wake_tick = xTaskGetTickCount();
    while (true) {
        // 用固定节拍读取传感器，串口日志仍保持低频，避免输出阻塞采样。
        if (xTaskDelayUntil(&last_wake_tick, pdMS_TO_TICKS(IMU_POLL_INTERVAL_MS)) == pdFALSE) {
            last_wake_tick = xTaskGetTickCount();
        }
        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        status_led_update(now_ms);
#ifdef CONFIG_BUTTERFLY_ENABLE_WEB_FLIGHT
        flight_runtime_service_stop(now_ms);
#endif

        if (imu_err == ESP_OK) {
            imu_mpu6050_sample_t imu_sample;
            esp_err_t read_err = imu_mpu6050_read(&imu_sample);
            if (read_err == ESP_OK) {
                imu_healthy = true;
#ifndef CONFIG_BUTTERFLY_ENABLE_WEB_FLIGHT
                imu_success_count++;
#endif
                if (imu_calibration_add_sample(&imu_calibration, &imu_sample)) {
                    ESP_LOGI(TAG, "IMU gyro bias raw: gx=%ld gy=%ld gz=%ld; restarts=%lu",
                             (long)imu_calibration.bias.x, (long)imu_calibration.bias.y,
                             (long)imu_calibration.bias.z,
                             (unsigned long)imu_calibration.restart_count);
                }
#ifdef CONFIG_BUTTERFLY_ENABLE_WEB_FLIGHT
                flight_runtime_feed_imu(&imu_sample, &imu_calibration, esp_timer_get_time());
#else
                if ((uint32_t)(now_ms - last_imu_log_ms) >= IMU_LOG_INTERVAL_MS) {
                    last_imu_log_ms = now_ms;
                    ESP_LOGI(TAG, "IMU raw: ax=%d ay=%d az=%d gx=%d gy=%d gz=%d",
                             imu_sample.accel_x, imu_sample.accel_y, imu_sample.accel_z,
                             imu_sample.gyro_x, imu_sample.gyro_y, imu_sample.gyro_z);
                    if (imu_calibration.ready) {
                        ESP_LOGI(TAG, "IMU gyro corrected raw: gx=%ld gy=%ld gz=%ld",
                                 (long)((int32_t)imu_sample.gyro_x - imu_calibration.bias.x),
                                 (long)((int32_t)imu_sample.gyro_y - imu_calibration.bias.y),
                                 (long)((int32_t)imu_sample.gyro_z - imu_calibration.bias.z));
                    }
                }
#endif
            } else {
#ifndef CONFIG_BUTTERFLY_ENABLE_WEB_FLIGHT
                imu_healthy = false;
                imu_error_count++;
                // 通信中断后重新收集静止窗口，避免沿用故障前的零偏。
                imu_calibration_init(&imu_calibration);
                status_led_set_state(STATUS_LED_FAULT, now_ms);
                if (imu_error_count == 1) {
                    ESP_LOGE(TAG, "MPU6050 sample read failed: %s", esp_err_to_name(read_err));
                }
#else
                const bool previously_healthy = imu_healthy;
                const uint32_t failure_ms = (uint32_t)(esp_timer_get_time() / 1000);
                imu_healthy = flight_runtime_note_imu_failure(failure_ms);
                // 一次 I2C 超时不销毁已经完成的静止标定；持续故障才撤销授权。
                if (!imu_healthy) {
                    imu_calibration_init(&imu_calibration);
                    if (previously_healthy) {
                        remote_state_request_stop_with_reason("IMU 连续读取失败或数据过期");
                    }
                    flight_runtime_service_stop(failure_ms);
                    status_led_set_state(STATUS_LED_FAULT, failure_ms);
                } else if (!imu_calibration.ready) {
                    // 初始零偏仍要求连续静止窗口，漏采不能计入标定样本数。
                    imu_calibration_init(&imu_calibration);
                }
#endif
            }
        }

#ifndef CONFIG_BUTTERFLY_ENABLE_WEB_FLIGHT
        if (imu_err == ESP_OK
            && (uint32_t)(now_ms - last_imu_stats_ms) >= IMU_STATS_INTERVAL_MS) {
            ESP_LOGI(TAG, "IMU sampling: %lu good/%lu ms, errors=%lu; calibration=%s (%u/%u, restarts=%lu)",
                     (unsigned long)imu_success_count,
                     (unsigned long)(now_ms - last_imu_stats_ms),
                     (unsigned long)imu_error_count,
                     imu_calibration.ready ? "ready" : "waiting",
                     (unsigned)imu_calibration.sample_count,
                     (unsigned)IMU_CALIBRATION_REQUIRED_SAMPLES,
                     (unsigned long)imu_calibration.restart_count);
            last_imu_stats_ms = now_ms;
            imu_success_count = 0;
            imu_error_count = 0;
        }
#endif

#ifdef CONFIG_BUTTERFLY_ENABLE_WEB_FLIGHT
        if (err == ESP_OK) {
            // 正式 5 ms 主循环采用分步采样，每拍仅读 1 次 ADC，满 16 次（约 80 ms）输出均值，消除 100 ms 阻塞尖峰。
            battery_sample_t sample;
            bool sample_ready = false;
            esp_err_t read_err = battery_monitor_step(&sample, &sample_ready);
            if (read_err != ESP_OK) {
                battery_guard_add_sample(&battery_guard, now_ms, false, 0);
                battery_has_sample = false;
                battery_read_failed = true;
            } else if (sample_ready) {
                battery_guard_add_sample(&battery_guard, now_ms, true, sample.battery_mv);
                battery_has_sample = true;
                battery_read_failed = false;
                battery_mv = sample.battery_mv;
                battery_last_ok_ms = now_ms;
            }
        }
#else
        if (err == ESP_OK && (uint32_t)(now_ms - last_sample_ms) >= BATTERY_POLL_INTERVAL_MS) {
            last_sample_ms = now_ms;
            battery_sample_t sample;
            esp_err_t read_err = battery_monitor_read(&sample);
            uint8_t previous_bad_count = battery_guard.bad_count;
            battery_guard_add_sample(&battery_guard, now_ms, read_err == ESP_OK,
                                     read_err == ESP_OK ? sample.battery_mv : 0);
            if (read_err == ESP_OK) {
                battery_has_sample = true;
                battery_read_failed = false;
                battery_mv = sample.battery_mv;
                battery_last_ok_ms = now_ms;
                if ((uint32_t)(now_ms - last_battery_log_ms) >= BATTERY_LOG_INTERVAL_MS) {
                    last_battery_log_ms = now_ms;
                    ESP_LOGI(TAG, "VBAT sense: %d mV; ADC: %d mV, ADC raw: %d; 连续异常=%u/%u",
                             sample.battery_mv, sample.adc_mv, sample.adc_raw,
                             (unsigned)battery_guard.bad_count, BATTERY_GUARD_CONFIRM_SAMPLES);
                }
                if (battery_guard.bad_count != previous_bad_count && battery_guard.bad_count > 0) {
                    ESP_LOGW(TAG, "电池读数超出保护范围：%d mV，连续异常=%u/%u",
                             sample.battery_mv, (unsigned)battery_guard.bad_count,
                             BATTERY_GUARD_CONFIRM_SAMPLES);
                }
            } else {
                battery_has_sample = false;
                battery_read_failed = true;
                if (battery_guard.bad_count != previous_bad_count
                    || (uint32_t)(now_ms - last_battery_log_ms) >= BATTERY_LOG_INTERVAL_MS) {
                    last_battery_log_ms = now_ms;
                    ESP_LOGE(TAG, "ADC 读取失败：%s，连续异常=%u/%u",
                             esp_err_to_name(read_err), (unsigned)battery_guard.bad_count,
                             BATTERY_GUARD_CONFIRM_SAMPLES);
                }
            }
            if (previous_bad_count > 0 && battery_guard.bad_count == 0) {
                ESP_LOGI(TAG, "电池采样恢复正常，连续异常计数已清零");
            }
        }
#endif

        // I/O 完成后重新取时，安全准入和超时检查不能沿用读取前的时间。
        now_ms = (uint32_t)(esp_timer_get_time() / 1000);

#ifdef CONFIG_BUTTERFLY_ENABLE_SERVO_BENCH
        bool bench_conditions_ok = servo_err == ESP_OK && err == ESP_OK
                                   && imu_healthy && imu_calibration.ready
                                   && battery_guard_is_ready(&battery_guard, now_ms);
#endif
#ifdef CONFIG_BUTTERFLY_ENABLE_MOTION_CONSOLE
        if (motion_console_ready) {
            motion_console_poll();
        }
#endif
#ifndef CONFIG_BUTTERFLY_ENABLE_WEB_FLIGHT
        if (remote_state_take_stop_request()) {
#ifdef CONFIG_BUTTERFLY_ENABLE_SERVO_BENCH
            esp_err_t stop_err = servo_bench_force_stop();
            if (stop_err != ESP_OK) {
                ESP_LOGE(TAG, "网页停止 PWM 失败：%s", esp_err_to_name(stop_err));
            }
#endif
        }
        // 网页飞行模式由 flight_runtime_service_stop() 统一处理超时，此处不再重复加锁。
        remote_state_expire_command(now_ms);
#endif
#ifdef CONFIG_BUTTERFLY_ENABLE_SERVO_BENCH
        if (servo_err == ESP_OK) {
            servo_bench_update(now_ms, bench_conditions_ok);
        }
#endif
#ifdef CONFIG_BUTTERFLY_ENABLE_WEB_FLIGHT
        const bool physical_ready = servo_err == ESP_OK && err == ESP_OK && wifi_err == ESP_OK
                                    && imu_healthy && imu_calibration.ready
                                    && battery_guard_is_ready(&battery_guard, now_ms);
        const char *physical_fault = servo_err != ESP_OK ? "PWM 初始化失败"
            : wifi_err != ESP_OK ? "网页服务未启动"
            : err != ESP_OK ? "ADC 初始化失败"
            : !imu_healthy ? "IMU 读取失败"
            : !imu_calibration.ready ? "等待 IMU 静止标定"
            : "电池电压异常、待确认或采样过期";
        flight_runtime_update(now_ms, physical_ready, physical_fault);
        remote_snapshot_t diagnosis;
        remote_state_snapshot(&diagnosis, now_ms);
        if (diagnosis.stop_count != last_reported_stop_count) {
            last_reported_stop_count = diagnosis.stop_count;
            // 只在新的停止事件打印一次，原因在网页中持续保留，避免高频日志阻塞控制。
            ESP_LOGW(TAG, "停止并锁定：%s；累计停止=%lu", diagnosis.last_stop_reason,
                     (unsigned long)diagnosis.stop_count);
        }
#endif

#ifdef CONFIG_BUTTERFLY_ENABLE_MOTION_CONSOLE
        if (motion_console_ready) {
            vofa_telemetry_update(now_ms, battery_mv,
                                  battery_has_sample && !battery_read_failed
                                      && (uint32_t)(now_ms - battery_last_ok_ms) <= 1500U);
        }
#endif

        remote_state_publish(battery_mv,
                             battery_has_sample && !battery_read_failed
                                 && (uint32_t)(now_ms - battery_last_ok_ms) <= 1500U,
                             battery_has_sample ? (uint32_t)(now_ms - battery_last_ok_ms)
                                                : UINT32_MAX,
                             imu_healthy, imu_calibration.ready,
#ifdef CONFIG_BUTTERFLY_ENABLE_SERVO_BENCH
                             servo_bench_is_active()
#else
                             false
#endif
        );

#ifdef CONFIG_BUTTERFLY_ENABLE_WEB_FLIGHT
        const bool client_connected = wifi_ap_has_client();
        if (client_connected) {
            client_ever_connected = true;
        }
#endif
        const bool battery_fault = battery_guard.bad_count >= BATTERY_GUARD_CONFIRM_SAMPLES
            || (battery_guard.sample_seen
                && (uint32_t)(now_ms - battery_guard.last_sample_ms)
                       > BATTERY_GUARD_MAX_SAMPLE_AGE_MS);
        if (
#ifdef CONFIG_BUTTERFLY_ENABLE_WEB_FLIGHT
            flight_runtime_is_armed()
#elif defined(CONFIG_BUTTERFLY_ENABLE_SERVO_BENCH)
            servo_bench_is_active()
#else
            false
#endif
        ) {
            status_led_set_state(STATUS_LED_ARMED, now_ms);
        } else if (
#ifdef CONFIG_BUTTERFLY_ENABLE_SERVO_BENCH
                   servo_err != ESP_OK ||
#endif
#ifdef CONFIG_BUTTERFLY_ENABLE_WEB_FLIGHT
                   flight_runtime_has_driver_fault() ||
#endif
                   err != ESP_OK || imu_err != ESP_OK || wifi_err != ESP_OK
                   || !imu_healthy) {
            status_led_set_state(STATUS_LED_FAULT, now_ms);
        } else if (battery_fault) {
            // 对齐架构文档第 3 节：电池持续异常或采样过期使用三短闪提示。
            status_led_set_state(STATUS_LED_BATTERY_LOW, now_ms);
        } else if (wifi_ap_has_client()) {
            status_led_set_state(STATUS_LED_CONNECTED, now_ms);
#ifdef CONFIG_BUTTERFLY_ENABLE_WEB_FLIGHT
        } else if (client_ever_connected) {
            // 曾连接手机后断开热点使用每秒二短闪提示失联。
            status_led_set_state(STATUS_LED_LINK_LOST, now_ms);
#endif
        } else {
            status_led_set_state(STATUS_LED_STANDBY, now_ms);
        }
    }
}
