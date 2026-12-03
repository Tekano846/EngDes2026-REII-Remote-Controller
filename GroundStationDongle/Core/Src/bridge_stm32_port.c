#include "bridge.h"
#include "crane_radio.h"
#include "main.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "usbd_cdc.h"
extern SPI_HandleTypeDef hspi1;
extern USBD_HandleTypeDef hUsbDeviceFS;
uint32_t Bridge_PortLock(void) { uint32_t state=__get_PRIMASK(); __disable_irq(); return state; }
void Bridge_PortUnlock(uint32_t state) { __set_PRIMASK(state); }
uint32_t Bridge_PortTick(void) { return HAL_GetTick(); }
int Bridge_PortUsbReady(void) {
    return hUsbDeviceFS.dev_state==USBD_STATE_CONFIGURED && hUsbDeviceFS.pClassData!=0;
}
int Bridge_PortUsbBusy(void) {
    uint32_t key=Bridge_PortLock();
    USBD_CDC_HandleTypeDef *cdc=(USBD_CDC_HandleTypeDef*)hUsbDeviceFS.pClassData;
    int busy=cdc && cdc->TxState!=0;
    Bridge_PortUnlock(key); return busy;
}
int Bridge_PortUsbSend(uint8_t *data,uint16_t len) {
    uint32_t key=Bridge_PortLock();
    int ok=Bridge_PortUsbReady() && !Bridge_PortUsbBusy() && CDC_Transmit_FS(data,len)==USBD_OK;
    Bridge_PortUnlock(key); return ok;
}
int Bridge_PortRadioInit(void) { return CraneRadio_Init(&hspi1); }
int Bridge_PortRadioSend(const CraneCommand *c,CraneTelemetry *t,uint8_t *valid) {
    return CraneRadio_Send(c,t,valid);
}
