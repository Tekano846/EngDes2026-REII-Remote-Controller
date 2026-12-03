#ifndef BRIDGE_H
#define BRIDGE_H
#include <stdint.h>
#include "crane_protocol.h"
#define BRIDGE_RADIO_PERIOD_MS 50u
#define BRIDGE_PC_LEASE_MS 250u
void Bridge_Init(void);
void Bridge_Poll(void);
/* Call from CDC receive callback; never performs SPI or USB transmission. */
void Bridge_ReceiveUsb(const uint8_t *data,uint32_t len);
/* Port implemented by bridge_stm32_port.c. Save and restore interrupt state. */
uint32_t Bridge_PortLock(void);
void Bridge_PortUnlock(uint32_t state);
uint32_t Bridge_PortTick(void);
int Bridge_PortUsbReady(void);
int Bridge_PortUsbBusy(void);
int Bridge_PortUsbSend(uint8_t *data,uint16_t len);
int Bridge_PortRadioInit(void);
/* Return 1=hardware ACK, 0=no ACK, -1=SPI error. tv=1 only for valid telemetry. */
int Bridge_PortRadioSend(const CraneCommand *cmd,CraneTelemetry *t,uint8_t *tv);
#endif
