#include "servo_bench.h"

#include "board_pins.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "sdkconfig.h"
#include "servo_motion.h"
#include "servo_pwm.h"

#define SERVO_BENCH_CLICK_MIN_MS 30U
#define SERVO_BENCH_STOP_GUARD_MS 100U
#define SERVO_BENCH_MOTION_LOG_INTERVAL_MS 500U

// 台架选择输出接口，左右镜像目标统一由运动模块生成。
#if defined(CONFIG_BUTTERFLY_SERVO_BENCH_BOTH)
#define SERVO_BENCH_OUTPUT SERVO_PWM_OUTPUT_BOTH
#define SERVO_BENCH_OUTPUT_NAME "H1+H2"
#elif defined(CONFIG_BUTTERFLY_SERVO_BENCH_H2)
#define SERVO_BENCH_OUTPUT SERVO_PWM_OUTPUT_H2
#define SERVO_BENCH_OUTPUT_NAME "H2"
#else
#define SERVO_BENCH_OUTPUT SERVO_PWM_OUTPUT_H1
#define SERVO_BENCH_OUTPUT_NAME "H1"
#endif

#ifdef CONFIG_BUTTERFLY_SERVO_BENCH_CENTER
#define SERVO_BENCH_MODE_NAME "固定中位"
#elif defined(CONFIG_BUTTERFLY_SERVO_BENCH_CONTROL)
#define SERVO_BENCH_MODE_NAME "空载运动控制"
#else
#define SERVO_BENCH_MODE_NAME "小幅往复"
#endif

static const char *TAG = "servo_bench";
static bool button_released_after_ready;
static bool button_was_pressed;
static bool active;
static bool used;
static bool readiness_announced;
static uint32_t pressed_since_ms;
static uint32_t started_ms;
static uint32_t last_motion_update_ms;
static uint32_t last_motion_log_ms;
static servo_motion_targets_t last_targets;
static servo_motion_control_t motion_control;

static servo_motion_targets_t bench_targets(uint32_t now_ms)
{
#ifdef CONFIG_BUTTERFLY_SERVO_BENCH_CENTER
    // 固定中位不推进运动相位，保留两路中位目标供机械安装位置核对。
    (void)now_ms;
    return servo_motion_targets(0);
#elif defined(CONFIG_BUTTERFLY_SERVO_BENCH_CONTROL)
    return servo_motion_control_update(&motion_control, now_ms);
#else
    return servo_motion_targets((uint32_t)(now_ms - started_ms));
#endif
}

static void log_targets(void)
{
    // 单路日志不将未启用的接口误报为正在输出。
    if (SERVO_BENCH_OUTPUT == SERVO_PWM_OUTPUT_BOTH) {
        ESP_LOGI(TAG, "双路%s台架：H1 左=%u us，H2 右=%u us，目标脉宽和=%u us",
                 SERVO_BENCH_MODE_NAME, (unsigned)last_targets.h1_pulse_us, (unsigned)last_targets.h2_pulse_us,
                 (unsigned)last_targets.h1_pulse_us + last_targets.h2_pulse_us);
    } else {
        const uint16_t pulse_us = SERVO_BENCH_OUTPUT == SERVO_PWM_OUTPUT_H1
                                  ? last_targets.h1_pulse_us : last_targets.h2_pulse_us;
        ESP_LOGI(TAG, "%s %s台架：目标脉宽=%u us",
                 SERVO_BENCH_OUTPUT_NAME, SERVO_BENCH_MODE_NAME, (unsigned)pulse_us);
    }
}

esp_err_t servo_bench_init(void)
{
    servo_motion_control_init(&motion_control);
    last_targets = servo_motion_targets(0);
    // BOOT 是启动配置脚，只有固件启动后才将它用作一次性台架触发键。
    const gpio_config_t button = {
        .pin_bit_mask = 1ULL << BOARD_BOOT_BUTTON_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    esp_err_t err = gpio_config(&button);
    if (err != ESP_OK) {
        return err;
    }
    err = servo_pwm_init(SERVO_BENCH_OUTPUT);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "台架已选择 %s/%s；H1/GPIO4 为左侧、H2/GPIO5 为右侧；等待 BOOT 手动启动",
                 SERVO_BENCH_OUTPUT_NAME, SERVO_BENCH_MODE_NAME);
    }
    return err;
}

void servo_bench_update(uint32_t now_ms, bool conditions_ok)
{
    if (used) {
        return;
    }

    if (active) {
        // 刚松开按键时忽略短暂触点反弹，之后再按 BOOT 可停止输出。
        if (!conditions_ok
            || ((uint32_t)(now_ms - started_ms) >= SERVO_BENCH_STOP_GUARD_MS
                && gpio_get_level(BOARD_BOOT_BUTTON_GPIO) == 0)) {
            esp_err_t err = servo_pwm_stop();
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "PWM 停止失败：%s", esp_err_to_name(err));
            }
            active = false;
            used = true;
            ESP_LOGI(TAG, "%s %s测试已停止（%s）；再次测试请复位飞控",
                     SERVO_BENCH_OUTPUT_NAME, SERVO_BENCH_MODE_NAME,
                     conditions_ok ? "按下 BOOT" : "电池或 IMU 条件失效");
            return;
        }

        // 先处理停止条件，再更新目标；采样延迟时不补发堆积的历史脉宽。
        if ((uint32_t)(now_ms - last_motion_update_ms) >= SERVO_MOTION_UPDATE_INTERVAL_MS) {
            last_motion_update_ms = now_ms;
            const servo_motion_targets_t targets = bench_targets(now_ms);
            if (targets.h1_pulse_us != last_targets.h1_pulse_us
                || targets.h2_pulse_us != last_targets.h2_pulse_us) {
                esp_err_t err = servo_pwm_set_pulses_us(targets.h1_pulse_us, targets.h2_pulse_us);
                if (err != ESP_OK) {
                    esp_err_t stop_err = servo_bench_force_stop();
                    ESP_LOGE(TAG, "%s 脉宽更新失败：%s；本次试验已锁定，请复位后重试",
                             SERVO_BENCH_OUTPUT_NAME, esp_err_to_name(err));
                    if (stop_err != ESP_OK) {
                        ESP_LOGE(TAG, "PWM 停止失败：%s", esp_err_to_name(stop_err));
                    }
                    return;
                }
                last_targets = targets;
            }
        }
        if ((uint32_t)(now_ms - last_motion_log_ms) >= SERVO_BENCH_MOTION_LOG_INTERVAL_MS) {
            last_motion_log_ms = now_ms;
            log_targets();
        }
        return;
    }

    if (!conditions_ok) {
        button_released_after_ready = false;
        button_was_pressed = false;
        return;
    }

    // 仅在本次试验首次满足条件时提示，停止锁定后不会再次显示可启动。
    if (!readiness_announced) {
        readiness_announced = true;
        ESP_LOGI(TAG, "台架条件已就绪：点按并松开 BOOT，启动 %s %s PWM",
                 SERVO_BENCH_OUTPUT_NAME, SERVO_BENCH_MODE_NAME);
    }
    bool pressed = gpio_get_level(BOARD_BOOT_BUTTON_GPIO) == 0;
    if (!button_released_after_ready) {
        if (!pressed) {
            button_released_after_ready = true;
        }
        return;
    }

    if (pressed) {
        if (!button_was_pressed) {
            pressed_since_ms = now_ms;
            button_was_pressed = true;
        }
        return;
    }

    // 在松开时确认一次有效点按，避免触点抖动直接启动舵机。
    if (button_was_pressed && (uint32_t)(now_ms - pressed_since_ms) >= SERVO_BENCH_CLICK_MIN_MS) {
        esp_err_t err = servo_pwm_set_pulses_us(SERVO_PWM_CENTER_US, SERVO_PWM_CENTER_US);
        if (err == ESP_OK) {
            active = true;
            started_ms = now_ms;
            last_motion_update_ms = now_ms;
            last_motion_log_ms = now_ms;
            servo_motion_control_start(&motion_control, now_ms);
            last_targets = bench_targets(now_ms);
#ifdef CONFIG_BUTTERFLY_SERVO_BENCH_CENTER
            ESP_LOGI(TAG, "%s 固定中位 PWM 已启动：%u Hz，所选接口保持 %u us；再次按 BOOT 停止",
                     SERVO_BENCH_OUTPUT_NAME, SERVO_PWM_FREQUENCY_HZ, SERVO_PWM_CENTER_US);
#elif defined(CONFIG_BUTTERFLY_SERVO_BENCH_CONTROL)
            ESP_LOGI(TAG, "%s 空载运动控制已启动：PWM=%u Hz；半幅=%u us，周期=%u ms，差动=%d us，偏置=%d us",
                     SERVO_BENCH_OUTPUT_NAME, SERVO_PWM_FREQUENCY_HZ,
                     motion_control.target.amplitude_us, motion_control.target.period_ms,
                     motion_control.target.turn_us, motion_control.target.pitch_us);
            ESP_LOGI(TAG, "保持中位 %u ms 后平滑起振；串口仅调参，BOOT 或 stop 立即停止并锁定",
                     SERVO_MOTION_CENTER_HOLD_MS);
#else
            ESP_LOGI(TAG, "%s 小幅往复 PWM 已启动：%u Hz，%u～%u us，往复周期=%u ms",
                     SERVO_BENCH_OUTPUT_NAME, SERVO_PWM_FREQUENCY_HZ,
                     SERVO_PWM_CENTER_US - SERVO_MOTION_AMPLITUDE_US,
                     SERVO_PWM_CENTER_US + SERVO_MOTION_AMPLITUDE_US,
                     SERVO_MOTION_PERIOD_MS);
            ESP_LOGI(TAG, "先保持中位 %u ms，再缓慢往复；再次按 BOOT 停止",
                     SERVO_MOTION_CENTER_HOLD_MS);
#endif
        } else {
            used = true;
            servo_pwm_stop();
            ESP_LOGE(TAG, "%s %s PWM 启动失败：%s",
                     SERVO_BENCH_OUTPUT_NAME, SERVO_BENCH_MODE_NAME, esp_err_to_name(err));
        }
    }
    button_was_pressed = false;
}

bool servo_bench_is_active(void)
{
    return active;
}

esp_err_t servo_bench_force_stop(void)
{
    // 停止后锁定本次台架试验，避免网页或按键再次启动输出。
    used = true;
    active = false;
    return servo_pwm_stop();
}

esp_err_t servo_bench_set_motion_config(const servo_motion_config_t *config)
{
#ifdef CONFIG_BUTTERFLY_SERVO_BENCH_CONTROL
    if (used) {
        return ESP_ERR_INVALID_STATE;
    }
    return servo_motion_control_set_config(&motion_control, config)
           ? ESP_OK : ESP_ERR_INVALID_ARG;
#else
    (void)config;
    return ESP_ERR_INVALID_STATE;
#endif
}

void servo_bench_get_status(servo_bench_status_t *status)
{
    status->target = motion_control.target;
    status->pulses = last_targets;
#ifdef CONFIG_BUTTERFLY_SERVO_BENCH_CONTROL
    status->control_enabled = true;
#else
    status->control_enabled = false;
#endif
    status->active = active;
    status->locked = used;
}
