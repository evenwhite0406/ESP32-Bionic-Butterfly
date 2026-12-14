#include "board.h"

#include "board_pins.h"

esp_err_t board_init(void)
{
    // 上电先将两路信号保持低电平，等待台架启动或网页明确解锁。
    esp_err_t err = gpio_set_level(BOARD_SERVO_1_GPIO, 0);
    if (err != ESP_OK) {
        return err;
    }

    err = gpio_set_level(BOARD_SERVO_2_GPIO, 0);
    if (err != ESP_OK) {
        return err;
    }

    const gpio_config_t servo_gpio_config = {
        .pin_bit_mask = (1ULL << BOARD_SERVO_1_GPIO) | (1ULL << BOARD_SERVO_2_GPIO),
        .mode = GPIO_MODE_OUTPUT,
    };
    return gpio_config(&servo_gpio_config);
}
