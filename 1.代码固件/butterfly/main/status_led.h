#pragma once

#include <stdint.h>

#include "esp_err.h"

typedef enum {
    STATUS_LED_STANDBY,
    STATUS_LED_ADVERTISING,
    STATUS_LED_CONNECTED,
    STATUS_LED_ARMED,
    STATUS_LED_LINK_LOST,
    STATUS_LED_BATTERY_LOW,
    STATUS_LED_FAULT,
} status_led_state_t;

esp_err_t status_led_init(void);
void status_led_set_state(status_led_state_t state, uint32_t now_ms);
void status_led_update(uint32_t now_ms);
