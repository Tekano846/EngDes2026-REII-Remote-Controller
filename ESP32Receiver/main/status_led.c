#include "status_led.h"
#include "crane_protocol.h"
#include "led_strip.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdatomic.h>
#include <math.h>
static atomic_uint drive_flags;
static void led_task(void *arg)
{
    led_strip_handle_t strip = arg;
    unsigned step = 0;
    for (;;) {
        unsigned flags = atomic_load(&drive_flags);
        uint8_t b = (uint8_t)(30.0f * (1.0f - cosf(6.283185307f * step / 60.0f)));
        bool fault = flags & (DRIVE_TRIP | DRIVE_FAULT | DRIVE_FAULT_LATCH | DRIVE_OVERLOAD);
        bool motion = flags & (DRIVE_PWM | DRIVE_LATERAL_PWM);
        led_strip_set_pixel(strip, 0, fault || motion ? b : 0, fault ? 0 : motion ? b/3 : b, 0);
        led_strip_refresh(strip);
        step = (step+1)%60;
        vTaskDelay(pdMS_TO_TICKS(20) ? pdMS_TO_TICKS(20) : 1);
    }
}
void status_led_update(uint16_t flags) { atomic_store(&drive_flags, flags); }
esp_err_t status_led_start(int gpio)
{
    led_strip_handle_t strip;
    led_strip_config_t cfg = {.strip_gpio_num=gpio,.max_leds=1,.led_model=LED_MODEL_WS2812,.color_component_format=LED_STRIP_COLOR_COMPONENT_FMT_GRB};
    led_strip_rmt_config_t rmt = {.clk_src=RMT_CLK_SRC_DEFAULT,.resolution_hz=10000000,.flags.with_dma=false};
    esp_err_t err=led_strip_new_rmt_device(&cfg,&rmt,&strip);
    if(err!=ESP_OK) return err;
    led_strip_clear(strip);
    if(xTaskCreate(led_task,"status_led",2048,strip,tskIDLE_PRIORITY+1,NULL)!=pdPASS) {led_strip_del(strip);return ESP_ERR_NO_MEM;}
    return ESP_OK;
}
