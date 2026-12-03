#ifndef CRANE_RADIO_H
#define CRANE_RADIO_H
#include "stm32f4xx_hal.h"
#include "crane_protocol.h"
int CraneRadio_Init(SPI_HandleTypeDef *spi);
int CraneRadio_Send(const CraneCommand *c,CraneTelemetry *t,uint8_t *valid);
#endif
