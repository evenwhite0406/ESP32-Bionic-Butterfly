#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "servo_pwm.h"
#include "board_pins.h"
#include "driver/ledc.h"

#define CHECK(expression) do { if (!(expression)) return __LINE__; } while (0)

static ledc_timer_config_t timer;
static ledc_channel_config_t channels[2];
static int timer_calls;
static int config_calls;
static int set_calls;
static int update_calls;
static int stop_calls[2];
static uint32_t pending_duty[2];
static uint32_t applied_duty[2];
static bool channel_running[2];
static int fail_config_channel = -1;
static int fail_set_call;
static int fail_update_call;
static int fail_stop_channel = -1;
static int gpio_level_calls[10];
static int gpio_levels[10];
static int fallback_calls;
static gpio_config_t fallback;
static bool fail_fallback;

const char *esp_err_to_name(esp_err_t error) { (void)error; return "测试故障"; }
void test_log(const char *tag, const char *format, ...) { (void)tag; (void)format; }
esp_err_t ledc_timer_config(const ledc_timer_config_t *config)
{
    timer = *config;
    timer_calls++;
    return ESP_OK;
}
esp_err_t ledc_channel_config(const ledc_channel_config_t *config)
{
    channels[config->channel] = *config;
    config_calls++;
    return config->channel == fail_config_channel ? ESP_FAIL : ESP_OK;
}
esp_err_t ledc_set_duty(int mode, ledc_channel_t channel, uint32_t duty)
{
    (void)mode;
    set_calls++;
    if (set_calls == fail_set_call) return ESP_FAIL;
    pending_duty[channel] = duty;
    return ESP_OK;
}
esp_err_t ledc_update_duty(int mode, ledc_channel_t channel)
{
    (void)mode;
    update_calls++;
    if (update_calls == fail_update_call) return ESP_FAIL;
    applied_duty[channel] = pending_duty[channel];
    channel_running[channel] = true;
    return ESP_OK;
}
esp_err_t ledc_stop(int mode, ledc_channel_t channel, uint32_t idle)
{
    (void)mode;
    if (idle != 0) abort();
    stop_calls[channel]++;
    if (channel == fail_stop_channel) return ESP_FAIL;
    channel_running[channel] = false;
    return ESP_OK;
}
esp_err_t gpio_set_level(gpio_num_t gpio, uint32_t level)
{
    gpio_level_calls[gpio]++;
    gpio_levels[gpio] = (int)level;
    return ESP_OK;
}
esp_err_t gpio_config(const gpio_config_t *config)
{
    fallback = *config;
    fallback_calls++;
    if (fail_fallback) return ESP_FAIL;
    if (config->pin_bit_mask & (1ULL << GPIO_NUM_4)) channel_running[0] = false;
    if (config->pin_bit_mask & (1ULL << GPIO_NUM_5)) channel_running[1] = false;
    return ESP_OK;
}

int test_pwm_bench_profile_and_bounds(void)
{
    CHECK(servo_pwm_init(SERVO_PWM_OUTPUT_BOTH) == ESP_OK);
    CHECK(timer.freq_hz == 333 && timer.duty_resolution == LEDC_TIMER_14_BIT);
    CHECK(servo_pwm_set_pulses_us(0, UINT16_MAX) == ESP_OK);
    // 1470/1570us 在333Hz、14位下的最近刻度，不能沿用50Hz的计数值。
    CHECK(applied_duty[0] == 8020 && applied_duty[1] == 8566);
    CHECK(servo_pwm_set_pulses_us(1520, 1520) == ESP_OK);
    CHECK(applied_duty[0] == 8293 && applied_duty[1] == 8293);
    return 0;
}

int test_pwm_formal_profile_and_bounds(void)
{
    CHECK(servo_pwm_init_flight() == ESP_OK);
    CHECK(timer.freq_hz == 50 && timer.duty_resolution == LEDC_TIMER_14_BIT);
    CHECK(servo_pwm_set_pulses_us(0, UINT16_MAX) == ESP_OK);
    CHECK(applied_duty[0] == 410 && applied_duty[1] == 2048);
    CHECK(servo_pwm_set_pulses_us(1520, 1520) == ESP_OK);
    CHECK(applied_duty[0] == 1245 && applied_duty[1] == 1245);
    return 0;
}

int test_pwm_startup_stopped_and_exclusive_init(void)
{
    CHECK(servo_pwm_set_pulses_us(1520, 1520) == ESP_ERR_INVALID_STATE);
    CHECK(servo_pwm_init_flight() == ESP_OK);
    CHECK(config_calls == 2 && timer_calls == 1);
    CHECK(channels[0].gpio_num == GPIO_NUM_4 && channels[1].gpio_num == GPIO_NUM_5);
    CHECK(channels[0].duty == 0 && channels[1].duty == 0);
    CHECK(channels[0].hpoint == 0 && channels[1].hpoint == 0);
    CHECK(stop_calls[0] == 1 && stop_calls[1] == 1 && update_calls == 0);
    CHECK(!channel_running[0] && !channel_running[1]);
    CHECK(servo_pwm_init(SERVO_PWM_OUTPUT_BOTH) == ESP_ERR_INVALID_STATE);
    CHECK(servo_pwm_init_flight() == ESP_ERR_INVALID_STATE);
    CHECK(timer_calls == 1 && config_calls == 2);
    return 0;
}

int test_pwm_bench_blocks_formal_init(void)
{
    CHECK(servo_pwm_init(SERVO_PWM_OUTPUT_BOTH) == ESP_OK);
    CHECK(servo_pwm_init_flight() == ESP_ERR_INVALID_STATE);
    CHECK(timer.freq_hz == 333 && timer_calls == 1);
    return 0;
}

int test_pwm_only_selected_channel_is_used(void)
{
    CHECK(servo_pwm_init(SERVO_PWM_OUTPUT_H2) == ESP_OK);
    CHECK(config_calls == 1 && channels[1].gpio_num == GPIO_NUM_5);
    CHECK(servo_pwm_set_pulses_us(0, 1520) == ESP_OK);
    CHECK(set_calls == 1 && update_calls == 1);
    CHECK(applied_duty[0] == 0 && applied_duty[1] == 8293);
    CHECK(servo_pwm_stop() == ESP_OK);
    CHECK(stop_calls[0] == 0 && stop_calls[1] == 2);
    return 0;
}

int test_pwm_second_channel_config_failure_cleans_both(void)
{
    fail_config_channel = LEDC_CHANNEL_1;
    CHECK(servo_pwm_init_flight() == ESP_FAIL);
    CHECK(config_calls == 2 && stop_calls[0] == 2 && stop_calls[1] == 1);
    CHECK(servo_pwm_set_pulses_us(1520, 1520) == ESP_ERR_INVALID_STATE);
    CHECK(servo_pwm_init_flight() == ESP_ERR_INVALID_STATE);
    CHECK(!channel_running[0] && !channel_running[1]);
    return 0;
}

int test_pwm_second_write_failure_stops_and_locks(void)
{
    CHECK(servo_pwm_init_flight() == ESP_OK);
    fail_set_call = 2;
    CHECK(servo_pwm_set_pulses_us(900, 2000) == ESP_FAIL);
    CHECK(update_calls == 0 && stop_calls[0] == 2 && stop_calls[1] == 2);
    CHECK(!channel_running[0] && !channel_running[1]);
    CHECK(servo_pwm_set_pulses_us(1520, 1520) == ESP_ERR_INVALID_STATE);
    CHECK(set_calls == 2);
    return 0;
}

int test_pwm_second_update_failure_stops_partial_output(void)
{
    CHECK(servo_pwm_init_flight() == ESP_OK);
    fail_update_call = 2;
    CHECK(servo_pwm_set_pulses_us(900, 2000) == ESP_FAIL);
    CHECK(update_calls == 2 && stop_calls[0] == 2 && stop_calls[1] == 2);
    CHECK(!channel_running[0] && !channel_running[1]);
    CHECK(servo_pwm_set_pulses_us(1520, 1520) == ESP_ERR_INVALID_STATE);
    return 0;
}

int test_pwm_stop_failure_falls_back_to_low_gpio(void)
{
    CHECK(servo_pwm_init_flight() == ESP_OK);
    CHECK(servo_pwm_set_pulses_us(1520, 1520) == ESP_OK);
    fail_stop_channel = LEDC_CHANNEL_0;
    CHECK(servo_pwm_stop() == ESP_FAIL);
    CHECK(stop_calls[0] == 2 && stop_calls[1] == 2);
    CHECK(fallback_calls == 1 && fallback.mode == GPIO_MODE_OUTPUT);
    CHECK(fallback.pin_bit_mask == ((1ULL << GPIO_NUM_4) | (1ULL << GPIO_NUM_5)));
    CHECK(gpio_level_calls[4] == 1 && gpio_level_calls[5] == 1);
    CHECK(gpio_levels[4] == 0 && gpio_levels[5] == 0);
    CHECK(!channel_running[0] && !channel_running[1]);
    CHECK(servo_pwm_set_pulses_us(1520, 1520) == ESP_ERR_INVALID_STATE);
    return 0;
}

int test_pwm_initial_stop_failure_locks_driver(void)
{
    fail_stop_channel = LEDC_CHANNEL_1;
    CHECK(servo_pwm_init_flight() == ESP_FAIL);
    CHECK(stop_calls[0] == 2 && stop_calls[1] == 2);
    CHECK(fallback_calls == 1 && gpio_levels[4] == 0 && gpio_levels[5] == 0);
    CHECK(servo_pwm_set_pulses_us(1520, 1520) == ESP_ERR_INVALID_STATE);
    return 0;
}

int test_pwm_gpio_fallback_failure_remains_locked(void)
{
    CHECK(servo_pwm_init_flight() == ESP_OK);
    CHECK(servo_pwm_set_pulses_us(1520, 1520) == ESP_OK);
    fail_stop_channel = LEDC_CHANNEL_0;
    fail_fallback = true;
    CHECK(servo_pwm_stop() == ESP_FAIL);
    CHECK(fallback_calls == 1 && gpio_level_calls[4] == 1 && gpio_level_calls[5] == 1);
    CHECK(servo_pwm_set_pulses_us(1520, 1520) == ESP_ERR_INVALID_STATE);
    CHECK(servo_pwm_init_flight() == ESP_ERR_INVALID_STATE);
    return 0;
}
