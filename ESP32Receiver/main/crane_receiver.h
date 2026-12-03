#ifndef CRANE_RECEIVER_H
#define CRANE_RECEIVER_H
#include "driver/spi_master.h"
#include "mcp23017.h"
esp_err_t crane_receiver_start(spi_host_device_t host, mcp23017_handle_t *expander);
void crane_receiver_temperature(float temperature_c);
#endif
