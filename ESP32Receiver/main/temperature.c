#include "temperature.h"
#include "crane_receiver.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
/* Short bounded transactions on shared expander bus; never hold bus during conversion. */
static void delay_ms(unsigned ms) {vTaskDelay(pdMS_TO_TICKS(ms)+1);}
static esp_err_t read_sensor(i2c_master_dev_handle_t dev,float *temp,float *humidity)
{
    uint8_t status=0, cmd=0x71;
    esp_err_t err=i2c_master_transmit_receive(dev,&cmd,1,&status,1,10);
    if(err!=ESP_OK)return err;
    if((status&0x18)!=0x18){
        const uint8_t init[]={0xBE,0x08,0x00};
        err=i2c_master_transmit(dev,init,sizeof(init),10);
        if(err!=ESP_OK)return err;
        delay_ms(10);
    }
    const uint8_t trigger[]={0xAC,0x33,0x00};
    err=i2c_master_transmit(dev,trigger,sizeof(trigger),10);
    if(err!=ESP_OK)return err;
    delay_ms(80);
    uint8_t data[6];
    for(unsigned i=0;i<5;i++){
        err=i2c_master_receive(dev,data,sizeof(data),10);
        if(err!=ESP_OK)return err;
        if(!(data[0]&0x80)){
            if((data[0]&0x18)!=0x18)return ESP_ERR_INVALID_STATE;
            uint32_t h=((uint32_t)data[1]<<12)|((uint32_t)data[2]<<4)|(data[3]>>4);
            uint32_t t=((uint32_t)(data[3]&15)<<16)|((uint32_t)data[4]<<8)|data[5];
            *temp=t*(200.0f/1048576.0f)-50.0f;
            *humidity=h*(100.0f/1048576.0f);
            return ESP_OK;
        }
        delay_ms(20);
    }
    return ESP_ERR_TIMEOUT;
}
static void temperature_task(void *arg)
{
    i2c_master_dev_handle_t dev=arg;
    for(;;){
        float t,h;
        esp_err_t err=read_sensor(dev,&t,&h);
        if(err==ESP_OK){crane_receiver_temperature(t);ESP_LOGI("aht20","%.2f degC, %.2f %%RH",t,h);}
        else ESP_LOGW("aht20","Read failed: %s",esp_err_to_name(err));
        delay_ms(1000);
    }
}
esp_err_t temperature_start(i2c_master_bus_handle_t bus)
{
    i2c_device_config_t cfg={.dev_addr_length=I2C_ADDR_BIT_LEN_7,.device_address=0x38,.scl_speed_hz=100000};
    i2c_master_dev_handle_t dev;
    esp_err_t err=i2c_master_bus_add_device(bus,&cfg,&dev);
    if(err!=ESP_OK)return err;
    if(xTaskCreate(temperature_task,"aht20_poll",4096,dev,tskIDLE_PRIORITY+1,NULL)!=pdPASS){i2c_master_bus_rm_device(dev);return ESP_ERR_NO_MEM;}
    return ESP_OK;
}
