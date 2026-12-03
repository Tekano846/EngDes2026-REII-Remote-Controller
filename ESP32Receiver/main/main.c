/* Detached hoist and manual trolley bench test, controlled by the existing Qt / STM32 / nRF link. */
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "mcp23017.h"
#include "motion_port.h"
#include "hoist_board.h"
#include "crane_receiver.h"
#include "hoist_current.h"
#include "load_raw.h"
#include "temperature.h"
#include "status_led.h"
void app_main(void)
{
    ESP_ERROR_CHECK(motion_port_park());
    ESP_LOGW("bench","DETACHED MOTOR ONLY: no drum or suspended load; trolley wheels off beam; brake relay bench only; external E-stop and current protection required");
    gpio_config_t cs={.pin_bit_mask=(1ULL<<17)|(1ULL<<14)|(1ULL<<2),.mode=GPIO_MODE_OUTPUT};
    ESP_ERROR_CHECK(gpio_config(&cs));
    ESP_ERROR_CHECK(gpio_set_level(17,1)); ESP_ERROR_CHECK(gpio_set_level(14,1)); ESP_ERROR_CHECK(gpio_set_level(2,1));
    ESP_ERROR_CHECK(gpio_set_level(47,1)); ESP_ERROR_CHECK(gpio_set_direction(47,GPIO_MODE_OUTPUT));
    vTaskDelay(pdMS_TO_TICKS(150));
    i2c_master_bus_config_t bus={.i2c_port=-1,.sda_io_num=8,.scl_io_num=9,.clk_source=I2C_CLK_SRC_DEFAULT,.glitch_ignore_cnt=7,.flags.enable_internal_pullup=true};
    i2c_master_bus_handle_t i2c;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus,&i2c));
    static mcp23017_handle_t expander;
    ESP_ERROR_CHECK(mcp23017_init(i2c,MCP23017_I2C_ADDR_DEFAULT,&expander));
    ESP_ERROR_CHECK(mcp23017_probe(&expander));
    ESP_ERROR_CHECK(mcp23017_write_port(&expander,MCP23017_PORT_A,0));
    ESP_ERROR_CHECK(mcp23017_set_direction(&expander,MCP23017_PORT_A,(uint8_t)~PORT_A_OUTPUT_MASK));
    spi_bus_config_t spi={.sclk_io_num=12,.mosi_io_num=11,.miso_io_num=13,.quadwp_io_num=-1,.quadhd_io_num=-1};
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST,&spi,SPI_DMA_CH_AUTO));
    static ads1220_handle_t adc;
    esp_err_t adc_err=ads1220_init(SPI2_HOST,14,15,&adc);
    if(adc_err==ESP_OK) adc_err=ads1220_probe(&adc);
    if(adc_err==ESP_OK) adc_err=hoist_current_start(&adc);
    if(adc_err!=ESP_OK) ESP_LOGW("bench","Hoist current unavailable; hoist inhibited");
    if(load_raw_init()!=ESP_OK) ESP_LOGW("load","HX711 unavailable; check USB console and pins");
    ESP_ERROR_CHECK(motion_port_init(&expander));
    ESP_LOGW("bench", "Detached motor / brake relay bench; no suspended load");
    ESP_ERROR_CHECK(crane_receiver_start(SPI2_HOST,&expander));
    if(temperature_start(i2c)!=ESP_OK) ESP_LOGW("aht20","Temperature task unavailable");
    if(status_led_start(48)!=ESP_OK) ESP_LOGW("status_led","RGB LED unavailable");
}
