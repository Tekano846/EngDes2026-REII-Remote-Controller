#pragma once
#include "ads1220.h"
#include <stdbool.h>
esp_err_t hoist_current_start(ads1220_handle_t *adc);
bool hoist_current_ok(bool *overload, bool clear);

#include <stdint.h>
int16_t hoist_current_milliamps(void);
