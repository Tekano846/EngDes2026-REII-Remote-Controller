#include "load_raw.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "sdkconfig.h"
#define HX_SCK 43
#define HX_DOUT 44
static bool configured, valid;
static int32_t sample;
static int64_t last, last_log;
static portMUX_TYPE clock_lock=portMUX_INITIALIZER_UNLOCKED;
esp_err_t load_raw_init(void) {
#if defined(CONFIG_ESP_CONSOLE_UART) || defined(CONFIG_ESP_CONSOLE_UART_DEFAULT) || defined(CONFIG_ESP_CONSOLE_UART_CUSTOM)
    return ESP_ERR_INVALID_STATE;
#else
    esp_err_t e=gpio_set_level(HX_SCK,0);
    if(e==ESP_OK)e=gpio_set_direction(HX_SCK,GPIO_MODE_OUTPUT);
    if(e==ESP_OK)e=gpio_set_direction(HX_DOUT,GPIO_MODE_INPUT);
    if(e==ESP_OK)e=gpio_pullup_en(HX_DOUT);
    if(e!=ESP_OK)return e;
    gpio_set_level(HX_SCK,1); esp_rom_delay_us(80); gpio_set_level(HX_SCK,0);
    configured=true; return ESP_OK;
#endif
}
/* Single receiver task; never block waiting for DOUT. */
void load_raw_poll(void) {
    if(!configured || gpio_get_level(HX_DOUT))return;
    uint32_t bits=0;
    portENTER_CRITICAL(&clock_lock);
    for(unsigned i=0;i<25;i++) {
        gpio_set_level(HX_SCK,1); esp_rom_delay_us(1);
        if(i<24)bits=(bits<<1)|gpio_get_level(HX_DOUT);
        gpio_set_level(HX_SCK,0); esp_rom_delay_us(1);
    }
    portEXIT_CRITICAL(&clock_lock);
    sample=(int32_t)bits-((bits&0x800000u)?16777216:0);
    last=esp_timer_get_time();
    valid=gpio_get_level(HX_DOUT) && sample>-8388608 && sample<8388607;
    if(last-last_log>=200000) { ESP_LOGI("load","raw=%ld valid=%d (uncalibrated)",(long)sample,valid); last_log=last; }
}
bool load_raw_get(int32_t *raw) {
    if(!configured || !valid || esp_timer_get_time()-last>=800000)return false;
    *raw=sample; return true;
}
