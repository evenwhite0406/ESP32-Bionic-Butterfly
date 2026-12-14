#include "servo_pwm.h"

#include <stdbool.h>

#include "board_pins.h"
#include "flight_params.h"
#include "driver/ledc.h"
#include "esp_log.h"

#define SERVO_PWM_DUTY_BITS 14U

static const char *TAG = "servo_pwm";
static bool output_ready;
static uint8_t configured_outputs;
static uint32_t frequency_hz;
static uint16_t minimum_us;
static uint16_t maximum_us;

static esp_err_t stop_after_error(esp_err_t cause)
{
    // 故障后禁止再次提交目标，台架须复位后重新初始化。
    output_ready = false;
    esp_err_t stop_err = servo_pwm_stop();
    if (stop_err != ESP_OK) {
        ESP_LOGE(TAG, "故障后 PWM 关闭失败：%s", esp_err_to_name(stop_err));
    }
    return cause;
}

static esp_err_t configure_output(servo_pwm_output_t output, gpio_num_t gpio,
                                  ledc_channel_t channel_id)
{
    const ledc_channel_config_t channel = {
        .gpio_num = gpio,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = channel_id,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0,
    };
    // 配置失败可能已完成部分路由，先记录尝试过的通道，供故障清理使用。
    configured_outputs |= (uint8_t)output;
    esp_err_t err = ledc_channel_config(&channel);
    if (err != ESP_OK) {
        return err;
    }
    return ledc_stop(LEDC_LOW_SPEED_MODE, channel_id, 0);
}

static esp_err_t init_profile(servo_pwm_output_t output, uint32_t frequency,
                              uint16_t minimum, uint16_t maximum)
{
    if (output != SERVO_PWM_OUTPUT_H1 && output != SERVO_PWM_OUTPUT_H2
        && output != SERVO_PWM_OUTPUT_BOTH) {
        return ESP_ERR_INVALID_ARG;
    }
    if (configured_outputs != 0) {
        return ESP_ERR_INVALID_STATE;
    }

    // 两路使用同一定时器和相同起点；启动后不重新路由接口。
    const ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_14_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = frequency,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    esp_err_t err = ledc_timer_config(&timer);
    if (err != ESP_OK) {
        return err;
    }
    frequency_hz = frequency;
    minimum_us = minimum;
    maximum_us = maximum;

    if (output & SERVO_PWM_OUTPUT_H1) {
        err = configure_output(SERVO_PWM_OUTPUT_H1, BOARD_SERVO_1_GPIO, LEDC_CHANNEL_0);
        if (err != ESP_OK) {
            return stop_after_error(err);
        }
    }
    if (output & SERVO_PWM_OUTPUT_H2) {
        err = configure_output(SERVO_PWM_OUTPUT_H2, BOARD_SERVO_2_GPIO, LEDC_CHANNEL_1);
        if (err != ESP_OK) {
            return stop_after_error(err);
        }
    }
    output_ready = true;
    return ESP_OK;
}

esp_err_t servo_pwm_init(servo_pwm_output_t output)
{
    return init_profile(output, SERVO_PWM_FREQUENCY_HZ, SERVO_PWM_MIN_US, SERVO_PWM_MAX_US);
}

esp_err_t servo_pwm_init_flight(void)
{
    return init_profile(SERVO_PWM_OUTPUT_BOTH, FLIGHT_SERVO_PWM_HZ,
                         FLIGHT_SERVO_MIN_US, FLIGHT_SERVO_MAX_US);
}

static uint32_t pulse_to_duty(uint16_t pulse_us)
{
    // 按唯一初始化模式进行最终限幅，并把实际微秒换算为 LEDC 占空比。
    if (pulse_us < minimum_us) {
        pulse_us = minimum_us;
    } else if (pulse_us > maximum_us) {
        pulse_us = maximum_us;
    }

    return (uint32_t)(((uint64_t)pulse_us * frequency_hz
                       * (1U << SERVO_PWM_DUTY_BITS) + 500000U) / 1000000U);
}

esp_err_t servo_pwm_set_pulses_us(uint16_t h1_pulse_us, uint16_t h2_pulse_us)
{
    if (!output_ready) {
        return ESP_ERR_INVALID_STATE;
    }

    // 先写入两路目标，再串行更新；共享周期不等于两路更新具有原子锁存保证。
    // 普通 PWM 更新使用设置加更新接口，不依赖渐变服务。
    esp_err_t err;
    if (configured_outputs & SERVO_PWM_OUTPUT_H1) {
        err = ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, pulse_to_duty(h1_pulse_us));
        if (err != ESP_OK) {
            return stop_after_error(err);
        }
    }
    if (configured_outputs & SERVO_PWM_OUTPUT_H2) {
        err = ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, pulse_to_duty(h2_pulse_us));
        if (err != ESP_OK) {
            return stop_after_error(err);
        }
    }
    if (configured_outputs & SERVO_PWM_OUTPUT_H1) {
        err = ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
        if (err != ESP_OK) {
            return stop_after_error(err);
        }
    }
    if (configured_outputs & SERVO_PWM_OUTPUT_H2) {
        err = ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
        if (err != ESP_OK) {
            return stop_after_error(err);
        }
    }
    return ESP_OK;
}

esp_err_t servo_pwm_stop(void)
{
    esp_err_t result = ESP_OK;
    if (configured_outputs & SERVO_PWM_OUTPUT_H1) {
        result = ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
    }
    if (configured_outputs & SERVO_PWM_OUTPUT_H2) {
        // 即使第一路停止失败，也必须继续尝试关闭第二路。
        esp_err_t err = ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, 0);
        if (result == ESP_OK) {
            result = err;
        }
    }
    if (result != ESP_OK) {
        // 外设关断失败时将已尝试的接口恢复为普通低电平 GPIO，并锁定驱动。
        output_ready = false;
        uint64_t gpio_mask = 0;
        if (configured_outputs & SERVO_PWM_OUTPUT_H1) {
            gpio_set_level(BOARD_SERVO_1_GPIO, 0);
            gpio_mask |= 1ULL << BOARD_SERVO_1_GPIO;
        }
        if (configured_outputs & SERVO_PWM_OUTPUT_H2) {
            gpio_set_level(BOARD_SERVO_2_GPIO, 0);
            gpio_mask |= 1ULL << BOARD_SERVO_2_GPIO;
        }
        const gpio_config_t fallback = {
            .pin_bit_mask = gpio_mask,
            .mode = GPIO_MODE_OUTPUT,
        };
        esp_err_t gpio_err = gpio_config(&fallback);
        if (gpio_err != ESP_OK) {
            ESP_LOGE(TAG, "故障后 GPIO 低电平回退失败：%s", esp_err_to_name(gpio_err));
        }
    }
    return result;
}
