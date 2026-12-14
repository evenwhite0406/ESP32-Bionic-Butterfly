#pragma once

#include "driver/gpio.h"

// 这里集中维护与当前飞控 PCB 原理图对应的引脚映射。
#define BOARD_BATTERY_ADC_GPIO GPIO_NUM_0
#define BOARD_IMU_SCL_GPIO GPIO_NUM_1
#define BOARD_IMU_SDA_GPIO GPIO_NUM_3
// 用户已确认：从机身后端朝前看，H1 为左侧舵机，H2 为右侧舵机。
#define BOARD_SERVO_1_GPIO GPIO_NUM_4
#define BOARD_SERVO_2_GPIO GPIO_NUM_5
#define BOARD_IMU_AD0_GPIO GPIO_NUM_6
#define BOARD_IMU_INT_GPIO GPIO_NUM_7
#define BOARD_STATUS_LED_GPIO GPIO_NUM_8
#define BOARD_BOOT_BUTTON_GPIO GPIO_NUM_9
