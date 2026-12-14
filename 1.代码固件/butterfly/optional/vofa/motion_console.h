#pragma once

#include "esp_err.h"

// 复用现有控制台接收短命令，不改变控制台路由，也不安装新的串口驱动。
esp_err_t motion_console_init(void);
// 由主循环串行调用，每次最多读取 32 字节并执行一条完整命令。
void motion_console_poll(void);
