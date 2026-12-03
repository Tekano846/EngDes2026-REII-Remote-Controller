#include "nrf_receiver.h"
#include <string.h>
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hoist_board.h"
#define CE_MASK (1u << NRF_CE_BIT)
static mcp23017_handle_t *ce_io;
#define CSN_GPIO 17
static spi_device_handle_t radio;
/* Each call is one CSN-low transaction; ESP-IDF arbitrates the shared bus. */
static esp_err_t transfer(uint8_t command, const uint8_t *write, uint8_t *read, size_t n)
{
    if (n > 32) return ESP_ERR_INVALID_SIZE;
    uint8_t tx[33], rx[33];
    tx[0] = command;
    memset(tx + 1, 0xff, n);
    if (write) memcpy(tx + 1, write, n);
    spi_transaction_t t = { .length = (n + 1) * 8, .tx_buffer = tx, .rx_buffer = rx };
    esp_err_t err = spi_device_transmit(radio, &t);
    if (err == ESP_OK && read) memcpy(read, rx + 1, n);
    return err;
}
static esp_err_t write_reg(uint8_t reg, uint8_t value)
{ return transfer(0x20 | reg, &value, NULL, 1); }
static esp_err_t read_reg(uint8_t reg, uint8_t *value)
{ return transfer(reg, NULL, value, 1); }
static esp_err_t ce_set(bool high) {
    if (!ce_io) return ESP_ERR_INVALID_STATE;
    uint8_t pins;
    esp_err_t err=mcp23017_update_outputs(ce_io,MCP23017_PORT_A,CE_MASK,high?CE_MASK:0);
    if(err!=ESP_OK) return err;
    err=mcp23017_read_port(ce_io,MCP23017_PORT_A,&pins);
    if(err!=ESP_OK) return err;
    return (!!(pins & CE_MASK)==high)?ESP_OK:ESP_ERR_INVALID_RESPONSE;
}
void nrf_receiver_disable(void) { (void)ce_set(false); }
#define TRY(call) do { esp_err_t e = (call); if (e != ESP_OK) { nrf_receiver_disable(); return e; } } while (0)
esp_err_t nrf_receiver_init(spi_host_device_t host, mcp23017_handle_t *expander)
{
    ce_io = expander;
    TRY(ce_set(false));
    spi_device_interface_config_t config = {
        .clock_speed_hz = 1000000, .mode = 0, .spics_io_num = CSN_GPIO, .queue_size = 1
    };
    TRY(spi_bus_add_device(host, &config, &radio));
    vTaskDelay(pdMS_TO_TICKS(100));
    static const uint8_t address[5] = {0xe8, 0xe8, 0xf0, 0xf0, 0xe2};
    /* Match the uploaded Blackpill: 1 Mbps, channel 76, 5-byte address,
       2-byte hardware CRC, pipe 0 auto-ACK, dynamic/ACK payloads. */
    static const uint8_t settings[][2] = {
        {0x00,0x0c}, {0x01,0x01}, {0x02,0x01}, {0x03,0x03},
        {0x04,0x53}, {0x05,76}, {0x06,0x06}, {0x11,CRANE_CMD_SIZE}
    };
    for (size_t i = 0; i < sizeof(settings)/sizeof(settings[0]); ++i)
        TRY(write_reg(settings[i][0], settings[i][1]));
    TRY(transfer(0x2a, address, NULL, 5));
    TRY(transfer(0x30, address, NULL, 5));
    TRY(write_reg(0x1d, 0x06));
    uint8_t value;
    TRY(read_reg(0x1d, &value));
    if (value != 0x06) {
        uint8_t magic = 0x73;
        TRY(transfer(0x50, &magic, NULL, 1));
        TRY(write_reg(0x1d, 0x06));
    }
    TRY(write_reg(0x1c, 0x01));
    TRY(transfer(0xe1, NULL, NULL, 0));
    TRY(transfer(0xe2, NULL, NULL, 0));
    TRY(write_reg(0x07, 0x70));
    TRY(write_reg(0x00, 0x0f)); /* Power up in PRX mode. */
    vTaskDelay(pdMS_TO_TICKS(5));
    static const uint8_t expected[][2] = {
        {0x00,0x0f}, {0x01,1}, {0x02,1}, {0x03,3}, {0x05,76},
        {0x06,6}, {0x1c,1}, {0x1d,6}
    };
    for (size_t i = 0; i < sizeof(expected)/sizeof(expected[0]); ++i) {
        TRY(read_reg(expected[i][0], &value));
        if (value != expected[i][1]) return ESP_ERR_INVALID_RESPONSE;
    }
    uint8_t actual[5];
    TRY(transfer(0x0a, NULL, actual, 5));
    if (memcmp(actual, address, 5)) return ESP_ERR_INVALID_RESPONSE;
    /* CE remains low until initial telemetry is loaded by set_ack(). */
    return ESP_OK;
}
esp_err_t nrf_receiver_read(uint8_t *data, uint8_t *length)
{
    *length = 0;
    uint8_t fifo, width;
    TRY(read_reg(0x17, &fifo));
    if (fifo & 1) return ESP_OK;
    TRY(transfer(0x60, NULL, &width, 1));
    if (width == 0 || width > 32) {
        TRY(transfer(0xe2, NULL, NULL, 0));
        TRY(write_reg(0x07, 0x40));
        return ESP_ERR_INVALID_SIZE;
    }
    TRY(transfer(0x61, NULL, data, width));
    *length = width;
    TRY(write_reg(0x07, 0x40));
    return ESP_OK;
}
esp_err_t nrf_receiver_set_ack(const CraneTelemetry *telemetry)
{
    uint8_t payload[CRANE_TELEM_SIZE];
    Crane_EncodeTelemetry(payload, telemetry);
    /* Replace stale queued ACKs while not listening. The reply describes the
       last accepted command, so its sequence normally trails the next TX. */
    TRY(ce_set(false));
    esp_rom_delay_us(150);
    TRY(transfer(0xe1, NULL, NULL, 0));
    TRY(write_reg(0x07, 0x30));
    TRY(transfer(0xa8, payload, NULL, sizeof(payload)));
    TRY(ce_set(true));
    return ESP_OK;
}
