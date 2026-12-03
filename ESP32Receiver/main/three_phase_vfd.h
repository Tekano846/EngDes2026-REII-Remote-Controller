#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
esp_err_t vfd_init(void);
esp_err_t vfd_set(bool run, bool reverse, uint16_t speed, int64_t now_us);

uint16_t vfd_command_frequency_x10(void);

bool vfd_permit_drive(void);

esp_err_t vfd_decelerate(bool *complete);

/* Renew a bounded enabled-idle lease with all PWM outputs forced LOW. */
bool vfd_permit_idle(void);

bool vfd_stop_to_idle(void);
