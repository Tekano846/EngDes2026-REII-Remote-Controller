#ifndef NRF_RECEIVER_H
#define NRF_RECEIVER_H
#include "driver/spi_master.h"
#include "mcp23017.h"
#include "crane_protocol.h"
esp_err_t nrf_receiver_init(spi_host_device_t host, mcp23017_handle_t *expander);
/* Returns ESP_OK and length=0 when FIFO is empty. */
esp_err_t nrf_receiver_read(uint8_t *data, uint8_t *length);
esp_err_t nrf_receiver_set_ack(const CraneTelemetry *telemetry);
void nrf_receiver_disable(void);
#endif
