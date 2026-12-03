#pragma once
#include <stdint.h>
#include "esp_err.h"
enum {GPIO_MODE_INPUT,GPIO_MODE_OUTPUT,GPIO_MODE_INPUT_OUTPUT,GPIO_PULLUP_ENABLE,GPIO_PULLDOWN_ENABLE};
typedef struct { uint64_t pin_bit_mask; int mode,pull_up_en,pull_down_en; } gpio_config_t;
esp_err_t gpio_set_level(int pin, int value);
esp_err_t gpio_set_direction(int pin, int mode);
esp_err_t gpio_config(const gpio_config_t *cfg);
int gpio_get_level(int pin);
