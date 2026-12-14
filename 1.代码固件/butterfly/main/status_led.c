#include "status_led.h"

#include <stdbool.h>

#include "board_pins.h"

static status_led_state_t current_state = STATUS_LED_STANDBY;
static uint32_t state_started_ms;

esp_err_t status_led_init(void)
{
    // 电路为 3.3 V 经电阻接 LED，GPIO8 输出低电平时点亮。
    esp_err_t err = gpio_set_level(BOARD_STATUS_LED_GPIO, 1);
    if (err != ESP_OK) {
        return err;
    }

    const gpio_config_t led_config = {
        .pin_bit_mask = 1ULL << BOARD_STATUS_LED_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    return gpio_config(&led_config);
}

void status_led_set_state(status_led_state_t state, uint32_t now_ms)
{
    if (state != current_state) {
        current_state = state;
        state_started_ms = now_ms;
    }
}

void status_led_update(uint32_t now_ms)
{
    uint32_t elapsed_ms = now_ms - state_started_ms;
    bool led_on = false;

    switch (current_state) {
    case STATUS_LED_STANDBY:
    case STATUS_LED_ADVERTISING:
        led_on = elapsed_ms % 2000U < 100U;
        break;
    case STATUS_LED_CONNECTED: {
        uint32_t phase = elapsed_ms % 2000U;
        led_on = phase < 100U || (phase >= 200U && phase < 300U);
        break;
    }
    case STATUS_LED_ARMED:
        led_on = true;
        break;
    case STATUS_LED_LINK_LOST: {
        uint32_t phase = elapsed_ms % 1000U;
        led_on = phase < 100U || (phase >= 200U && phase < 300U);
        break;
    }
    case STATUS_LED_BATTERY_LOW: {
        uint32_t phase = elapsed_ms % 1000U;
        led_on = phase < 100U || (phase >= 200U && phase < 300U)
                 || (phase >= 400U && phase < 500U);
        break;
    }
    case STATUS_LED_FAULT:
        led_on = elapsed_ms % 200U < 100U;
        break;
    default:
        led_on = false;
        break;
    }

    gpio_set_level(BOARD_STATUS_LED_GPIO, led_on ? 0 : 1);
}
