#include "crane_radio.h"
#include "main.h"
#include <string.h>
#define SPI_TIMEOUT_MS 2u
#define RADIO_TIMEOUT_MS 15u
static SPI_HandleTypeDef *bus;
static void Ce(GPIO_PinState v) { HAL_GPIO_WritePin(NRF24_CE_GPIO_Port,NRF24_CE_Pin,v); }
static void Csn(GPIO_PinState v) { HAL_GPIO_WritePin(NRF24_CSN_GPIO_Port,NRF24_CSN_Pin,v); }
static int Transaction(uint8_t command,const uint8_t *write,uint8_t *read,uint8_t n) {
    uint8_t tx[33],rx[33];
    if(n>32u) return 0;
    tx[0]=command; memset(tx+1,0xff,n); if(write) memcpy(tx+1,write,n);
    Csn(GPIO_PIN_RESET);
    HAL_StatusTypeDef status=HAL_SPI_TransmitReceive(bus,tx,rx,(uint16_t)(n+1u),SPI_TIMEOUT_MS);
    Csn(GPIO_PIN_SET);
    if(status!=HAL_OK) return 0;
    if(read) memcpy(read,rx+1,n);
    return 1;
}
static int Write(uint8_t reg,uint8_t value) { return Transaction((uint8_t)(0x20u|reg),&value,0,1); }
static int Read(uint8_t reg,uint8_t *value) { return Transaction(reg,0,value,1); }
static int Verify(uint8_t reg,uint8_t expected) {
    uint8_t value=0; return Read(reg,&value) && value==expected;
}
int CraneRadio_Init(SPI_HandleTypeDef *spi) {
    static const uint8_t address[5]={0xe8,0xe8,0xf0,0xf0,0xe2};
    bus=spi; Ce(GPIO_PIN_RESET); Csn(GPIO_PIN_SET); HAL_Delay(100);
    if(!Write(0x00,0x0c) || !Write(0x01,0x01) || !Write(0x02,0x01) ||
       !Write(0x03,0x03) || !Write(0x04,0x53) || !Write(0x05,76) ||
       !Write(0x06,0x06) || !Transaction(0x30,address,0,5) ||
       !Transaction(0x2a,address,0,5) || !Write(0x1d,0x06)) return 0;
    if(!Verify(0x1d,0x06)) {
        uint8_t magic=0x73;
        if(!Transaction(0x50,&magic,0,1) || !Write(0x1d,0x06) || !Verify(0x1d,0x06)) return 0;
    }
    if(!Write(0x1c,0x01) || !Transaction(0xe1,0,0,0) || !Transaction(0xe2,0,0,0) ||
       !Write(0x07,0x70) || !Write(0x00,0x0e)) return 0;
    HAL_Delay(2);
    uint8_t tx_address[5],rx_address[5];
    if(!Transaction(0x10,0,tx_address,5) || !Transaction(0x0a,0,rx_address,5) ||
       memcmp(tx_address,address,5) || memcmp(rx_address,address,5)) return 0;
    return Verify(0x00,0x0e) && Verify(0x01,0x01) && Verify(0x02,0x01) &&
           Verify(0x03,0x03) && Verify(0x04,0x53) && Verify(0x05,76) &&
           Verify(0x06,0x06) && Verify(0x1c,0x01) && Verify(0x1d,0x06);
}
int CraneRadio_Send(const CraneCommand *c,CraneTelemetry *t,uint8_t *valid) {
    uint8_t payload[CRANE_CMD_SIZE],status=0;
    *valid=0; Ce(GPIO_PIN_RESET); Crane_EncodeCommand(payload,c);
    if(!Transaction(0xe1,0,0,0) || !Transaction(0xe2,0,0,0) || !Write(0x07,0x70) ||
       !Transaction(0xa0,payload,0,CRANE_CMD_SIZE)) return -1;
    Ce(GPIO_PIN_SET); HAL_Delay(1); Ce(GPIO_PIN_RESET);
    uint32_t start=HAL_GetTick();
    do {
        if(!Read(0x07,&status)) goto spi_fail;
        if(status & 0x30u) break;
    } while((uint32_t)(HAL_GetTick()-start)<RADIO_TIMEOUT_MS);
    int acked=(status & 0x20u) && !(status & 0x10u);
    if(acked) {
        for(unsigned i=0;i<3;i++) {
            uint8_t fifo=0,width=0,data[32];
            if(!Read(0x17,&fifo)) goto spi_fail;
            if(fifo & 0x01u) break;
            if(!Transaction(0x60,0,&width,1)) goto spi_fail;
            if(width==0 || width>32) { if(!Transaction(0xe2,0,0,0)) goto spi_fail; break; }
            if(!Transaction(0x61,0,data,width)) goto spi_fail;
            CraneTelemetry candidate;
            if(Crane_DecodeTelemetry(&candidate,data,width)) { *t=candidate; *valid=1; }
        }
    } else if(!Transaction(0xe1,0,0,0)) goto spi_fail;
    if(!Write(0x07,0x70)) goto spi_fail;
    return acked?1:0;
spi_fail:
    Ce(GPIO_PIN_RESET); *valid=0;
    /* Best-effort cleanup, with bounded SPI timeouts. */
    (void)Transaction(0xe1,0,0,0); (void)Transaction(0xe2,0,0,0); (void)Write(0x07,0x70);
    return -1;
}
