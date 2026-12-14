#pragma once

#include <stdbool.h>

#include "esp_err.h"

esp_err_t wifi_ap_start(void);
bool wifi_ap_has_client(void);
const char *wifi_ap_get_ssid(void);

