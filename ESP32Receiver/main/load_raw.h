#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
esp_err_t load_raw_init(void);
void load_raw_poll(void);
bool load_raw_get(int32_t *raw);
