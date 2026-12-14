#include "flight_runtime.h"

#include <math.h>
#include <stddef.h>

#include "board_pins.h"
#include "flight_control.h"
#include "flight_params.h"
#include "imu_attitude.h"
#include "remote_state.h"
#include "servo_pwm.h"
#include "esp_timer.h"

static flight_control_t control;
static imu_attitude_t attitude;
static imu_attitude_output_t measurement;
static esp_err_t driver_error;
static bool pwm_running;
static bool previous_boot_pressed;
static int64_t last_sample_us;
static uint32_t last_attitude_ms;
static uint32_t last_control_ms;
static uint32_t last_imu_read_ms;
static unsigned imu_read_failures;
static bool imu_read_seen;

static void stop_output(void)
{
    flight_control_stop(&control);
    if (pwm_running) {
        esp_err_t err = servo_pwm_stop();
        if (err != ESP_OK) {
            driver_error = err;
        }
        pwm_running = false;
    }
}

esp_err_t flight_runtime_init(uint32_t now_ms)
{
    flight_control_init(&control);
    imu_attitude_init(&attitude);
    measurement = (imu_attitude_output_t){0};
    last_control_ms = now_ms;
    last_sample_us = 0;
    last_attitude_ms = 0;
    last_imu_read_ms = 0;
    imu_read_failures = 0;
    imu_read_seen = false;
    pwm_running = false;
    previous_boot_pressed = false;
    driver_error = servo_pwm_init_flight();
    if (driver_error == ESP_OK) {
        const gpio_config_t boot = {
            .pin_bit_mask = 1ULL << BOARD_BOOT_BUTTON_GPIO,
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_ENABLE,
        };
        driver_error = gpio_config(&boot);
    }
    return driver_error;
}

void flight_runtime_invalidate_imu(void)
{
    measurement.valid = false;
    last_sample_us = 0;
    imu_attitude_init(&attitude);
}

bool flight_runtime_note_imu_failure(uint32_t now_ms)
{
    if (imu_read_failures < FLIGHT_IMU_ERROR_CONFIRM_SAMPLES) {
        imu_read_failures++;
    }
    const bool healthy = imu_read_seen
        && imu_read_failures < FLIGHT_IMU_ERROR_CONFIRM_SAMPLES
        && (uint32_t)(now_ms - last_imu_read_ms) <= FLIGHT_IMU_MAX_AGE_MS;
    if (!healthy) {
        flight_runtime_invalidate_imu();
    }
    return healthy;
}

void flight_runtime_feed_imu(const imu_mpu6050_sample_t *sample,
                              const imu_calibration_t *calibration, int64_t now_us)
{
    if (sample != NULL) {
        imu_read_failures = 0;
        last_imu_read_ms = (uint32_t)(now_us / 1000);
        imu_read_seen = true;
    }
    if (sample == NULL || calibration == NULL || !calibration->ready) {
        flight_runtime_invalidate_imu();
        return;
    }
    const float dt_s = last_sample_us == 0 ? FLIGHT_CONTROL_DT_MS / 1000.0f
                                           : (float)(now_us - last_sample_us) / 1000000.0f;
    last_sample_us = now_us;
    if (dt_s < IMU_ATTITUDE_MIN_DT_S || dt_s > IMU_ATTITUDE_MAX_DT_S) {
        // 超出有限宽限后重新建立滤波状态，不把长时间停顿伪装成正常采样。
        measurement.valid = false;
        imu_attitude_init(&attitude);
        return;
    }
    const float accel[3] = {
        sample->accel_x / FLIGHT_MPU_ACCEL_LSB_PER_G,
        sample->accel_y / FLIGHT_MPU_ACCEL_LSB_PER_G,
        sample->accel_z / FLIGHT_MPU_ACCEL_LSB_PER_G,
    };
    const float gyro[3] = {
        ((int32_t)sample->gyro_x - calibration->bias.x) / FLIGHT_MPU_GYRO_LSB_PER_DPS,
        ((int32_t)sample->gyro_y - calibration->bias.y) / FLIGHT_MPU_GYRO_LSB_PER_DPS,
        ((int32_t)sample->gyro_z - calibration->bias.z) / FLIGHT_MPU_GYRO_LSB_PER_DPS,
    };
    if (imu_attitude_update(&attitude, accel, gyro, dt_s, &measurement)) {
        last_attitude_ms = (uint32_t)(now_us / 1000);
    }
}

void flight_runtime_service_stop(uint32_t now_ms)
{
    const bool boot_pressed = gpio_get_level(BOARD_BOOT_BUTTON_GPIO) == 0;
    if (boot_pressed && !previous_boot_pressed) {
        // 正式模式 BOOT 仅停止，不能启动或重获授权。
        remote_state_request_stop_with_reason("BOOT 停止按键");
    }
    previous_boot_pressed = boot_pressed;
    remote_state_expire_command(now_ms);
    // 先领取已到达的停止请求；后到请求保持待处理，不能被无条件清掉后重新解锁。
    const bool stop_requested = remote_state_take_stop_request();
    remote_snapshot_t snapshot;
    remote_state_snapshot(&snapshot, now_ms);
    if (stop_requested || !snapshot.control_armed || boot_pressed) {
        stop_output();
    }
}

void flight_runtime_update(uint32_t now_ms, bool physical_ready, const char *physical_fault)
{
    flight_runtime_service_stop(now_ms);
    const bool timely = (uint32_t)(now_ms - last_control_ms) <= FLIGHT_CONTROL_MAX_GAP_MS;
    last_control_ms = now_ms;
    const bool attitude_ready = measurement.valid
        && (uint32_t)(now_ms - last_attitude_ms) <= FLIGHT_IMU_MAX_AGE_MS;
    const bool ready = physical_ready && attitude_ready && timely
                        && driver_error == ESP_OK && !previous_boot_pressed;
    const char *fault = driver_error != ESP_OK ? "PWM 驱动故障，须复位"
                       : previous_boot_pressed ? "BOOT 停止按键已按下"
                       : !physical_ready ? physical_fault
                       : !timely ? "控制节拍超时"
                       : !attitude_ready ? "姿态数据未就绪或过期" : "NONE";
    remote_snapshot_t snapshot;
    remote_state_snapshot(&snapshot, now_ms);
    if (!ready && snapshot.control_armed) {
        remote_state_request_stop_with_reason(fault);
        remote_state_snapshot(&snapshot, now_ms);
    }
    const flight_control_input_t input = {
        .permit = snapshot.control_armed && snapshot.command_fresh && !snapshot.stop_latched,
        .conditions_ok = ready,
        .auto_mode = snapshot.auto_mode,
        .generation = snapshot.generation,
        .strength = snapshot.intensity,
        .steering = snapshot.steering,
        .pitch_percent = snapshot.pitch_percent,
        .center_bias_percent = FLIGHT_DEFAULT_CENTER_BIAS_PERCENT,
        .roll_deg_x10 = (int16_t)lroundf(measurement.roll_deg * 10.0f),
        .pitch_deg_x10 = (int16_t)lroundf(measurement.pitch_deg * 10.0f),
        .gyro_x_dps_x10 = (int16_t)lroundf(measurement.roll_rate_dps * 10.0f),
        .gyro_y_dps_x10 = (int16_t)lroundf(measurement.pitch_rate_dps * 10.0f),
        .gyro_z_dps_x10 = (int16_t)lroundf(measurement.yaw_rate_dps * 10.0f),
    };
    flight_control_update(&control, &input);
    bool final_ready = ready;
    if (control.output.pwm_enabled) {
        // 状态锁覆盖最后一次授权检查和 PWM 提交，旧快照不能越过 STOP 或断线。
        // 持锁期间只调用驱动，不读取或发布遥控状态。
        const uint32_t commit_ms = (uint32_t)(esp_timer_get_time() / 1000);
        if ((uint32_t)(commit_ms - last_attitude_ms) > FLIGHT_IMU_MAX_AGE_MS) {
            // 最后检查过期也必须撤销授权，传感器恢复不能沿用旧命令自动复飞。
            remote_state_request_stop_with_reason("姿态数据过期");
            stop_output();
            final_ready = false;
            fault = "姿态数据过期";
        } else if (remote_state_begin_output(snapshot.generation, commit_ms)) {
            const uint32_t locked_ms = (uint32_t)(esp_timer_get_time() / 1000);
            if ((uint32_t)(locked_ms - last_attitude_ms) > FLIGHT_IMU_MAX_AGE_MS
                || gpio_get_level(BOARD_BOOT_BUTTON_GPIO) == 0) {
                // 等锁期间也可能超过数据时效或按下 BOOT；先释放状态锁再撤销授权。
                remote_state_end_output();
                remote_state_request_stop_with_reason(
                    gpio_get_level(BOARD_BOOT_BUTTON_GPIO) == 0 ? "BOOT 停止按键" : "姿态数据过期");
                stop_output();
                final_ready = false;
                fault = "提交前姿态过期或 BOOT 停止";
            } else {
                esp_err_t err = servo_pwm_set_pulses_us(control.output.pulses.left_us,
                                                        control.output.pulses.right_us);
                remote_state_end_output();
                if (err == ESP_OK) {
                    pwm_running = true;
                } else {
                    driver_error = err;
                    remote_state_request_stop_with_reason("PWM 驱动故障，须复位");
                    stop_output();
                }
            }
        } else {
            stop_output();
        }
    } else {
        stop_output();
    }
    final_ready = final_ready && driver_error == ESP_OK;
    remote_state_publish_flight(true, final_ready, control.output.armed,
        control.output.active, flight_control_stage_name(&control),
        flight_control_command_name(control.output.command),
        driver_error != ESP_OK ? "PWM 驱动故障，须复位" : fault);
}

bool flight_runtime_is_armed(void)
{
    return control.output.armed;
}

bool flight_runtime_is_active(void)
{
    return control.output.active;
}

bool flight_runtime_has_driver_fault(void)
{
    return driver_error != ESP_OK;
}
