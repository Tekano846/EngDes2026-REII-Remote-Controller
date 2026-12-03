#include "hoist_current.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>

static TaskHandle_t sampler;
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static int64_t last_window;
static int16_t current_ma;
static bool tripped, above;
static void ready(void *arg)
{
    (void)arg;
    BaseType_t wake = pdFALSE;
    vTaskNotifyGiveFromISR(sampler, &wake);
    if (wake) portYIELD_FROM_ISR();
}
static void sample_task(void *arg)
{
    ads1220_handle_t *adc = arg;
    double sum = 0;
    unsigned count = 0;
    int64_t start = 0;
    for (;;) {
        uint32_t events = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
        int32_t code;
        if (events != 1 || ads1220_read_sample(adc,&code) != ESP_OK ||
            code >= 8388606 || code <= -8388607) {
            portENTER_CRITICAL(&lock);
            last_window = 0;
            portEXIT_CRITICAL(&lock);
            sum = 0; count = 0; start = 0;
            continue;
        }
        double amps = code * (0.256 / (8388608.0 * 0.066));
        sum += amps * amps;
        if (++count < 60) continue;
        int64_t now = esp_timer_get_time();
        double rms = sqrt(sum / count);
        int16_t milliamps = (int16_t)lround(rms * 1000.0);
        bool high = rms > 2.0;
        if (!high) start = 0;
        else if (!start) start = now;
        portENTER_CRITICAL(&lock);
        current_ma = milliamps;
        above = high;
        if (high && now-start >= 5000000) tripped = true;
        last_window = now;
        portEXIT_CRITICAL(&lock);
        sum = 0; count = 0;
    }
}
esp_err_t hoist_current_start(ads1220_handle_t *adc)
{
    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;
    if (xTaskCreate(sample_task,"hoist_current",4096,adc,6,&sampler) != pdPASS)
        return ESP_ERR_NO_MEM;
    err = gpio_set_intr_type(adc->drdy_gpio,GPIO_INTR_NEGEDGE);
    if (err == ESP_OK) err = gpio_isr_handler_add(adc->drdy_gpio,ready,NULL);
    if (err == ESP_OK) err = ads1220_current_stream(adc);
    if (err != ESP_OK) {
        gpio_isr_handler_remove(adc->drdy_gpio);
        vTaskDelete(sampler);
    }
    return err;
}
bool hoist_current_ok(bool *overload, bool clear)
{
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&lock);
    bool fresh = last_window && now-last_window < 250000;
    if (clear && fresh && !above) tripped = false;
    *overload = tripped;
    if (clear && above) fresh = false;
    portEXIT_CRITICAL(&lock);
    return fresh;
}

int16_t hoist_current_milliamps(void)
{
    portENTER_CRITICAL(&lock);
    bool fresh = last_window && esp_timer_get_time() - last_window < 250000;
    int16_t value = fresh ? current_ma : -1;
    portEXIT_CRITICAL(&lock);
    return value;
}
