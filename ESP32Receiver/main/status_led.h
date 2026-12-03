#pragma once
#include <stdint.h>
#include "esp_err.h"
esp_err_t status_led_start(int gpio);
void status_led_update(uint16_t flags);
