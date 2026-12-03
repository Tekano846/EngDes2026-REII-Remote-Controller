#include "bridge.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <errno.h>
#include <ctype.h>
#define RX_COUNT 8u
#define LINE_SIZE 64u
#define TX_COUNT 16u
#define TX_SIZE 96u
/* RX ownership: ISR produces, main consumes. Access is protected by PortLock. */
typedef struct { uint8_t command; int16_t speed; uint32_t time; } Request;
static Request requests[RX_COUNT];
static volatile unsigned rx_head,rx_tail;
static volatile uint8_t stop_pending,estop_latched;
static volatile uint32_t rx_errors;
static char line[LINE_SIZE];
static unsigned line_len;
static uint8_t discard_line;
/* TX slots remain unchanged while USB owns their address. */
static char tx[TX_COUNT][TX_SIZE];
static uint16_t tx_len[TX_COUNT];
static unsigned tx_head,tx_tail;
static uint8_t tx_active,connected,radio_ready;
static uint32_t dropped,last_radio,last_motion,sequence,seen_errors;
static uint8_t desired;
static uint8_t reset_wait;
static uint32_t reset_seq, reset_started;
static int16_t speed;

static int Moving(uint8_t command) { return command>=CRANE_UP && command<=CRANE_RIGHT; }
static void Emit(const char *s) {
    unsigned next=(tx_head+1u)%TX_COUNT;
    if(next==tx_tail) { dropped++; return; }
    size_t n=strlen(s); if(n>=TX_SIZE) { dropped++; return; }
    memcpy(tx[tx_head],s,n+1); tx_len[tx_head]=(uint16_t)n; tx_head=next;
}
static void PumpUsb(void) {
    if(tx_active) { if(Bridge_PortUsbBusy()) return;
        tx_tail=(tx_tail+1u)%TX_COUNT; tx_active=0; }
    if(tx_tail!=tx_head && Bridge_PortUsbSend((uint8_t*)tx[tx_tail],tx_len[tx_tail])) tx_active=1;
}
static int Parse(char *s,uint8_t *cmd,int16_t *value) {
    while(isspace((unsigned char)*s)) s++;
    char *word=s; while(*s && !isspace((unsigned char)*s)) s++;
    if(*s) *s++='\0';
    while(isspace((unsigned char)*s)) s++;
    *value=0;
    if(!strcmp(word,"STOP")) *cmd=CRANE_STOP;
    else if(!strcmp(word,"ITRIP_TEST")) *cmd=CRANE_ITRIP_TEST;
    else if(!strcmp(word,"RESET_FAULT")) *cmd=CRANE_RESET_FAULT;
    else if(!strcmp(word,"ESTOP")) *cmd=CRANE_ESTOP;
    else if(!strcmp(word,"PING")) *cmd=CRANE_HEARTBEAT;
    else {
        if(!strcmp(word,"UP")) *cmd=CRANE_UP;
        else if(!strcmp(word,"DOWN")) *cmd=CRANE_DOWN;
        else if(!strcmp(word,"LEFT")) *cmd=CRANE_LEFT;
        else if(!strcmp(word,"RIGHT")) *cmd=CRANE_RIGHT;
        else return 0;
        if(!isdigit((unsigned char)*s)) return 0;
        errno=0; char *end; long v=strtol(s,&end,10);
        if(errno || end==s || v<0 || v>CRANE_MAX_SPEED) return 0;
        while(isspace((unsigned char)*end)) end++;
        if(*end) return 0;
        *value=(int16_t)v; return 1;
    }
    return *s=='\0';
}
void Bridge_ReceiveUsb(const uint8_t *data,uint32_t len) {
    uint32_t key=Bridge_PortLock();
    for(uint32_t i=0;i<len;i++) {
        char c=(char)data[i];
        if(c=='\r' || c=='\n') {
            if(!discard_line && line_len) {
                line[line_len]='\0'; uint8_t command; int16_t value;
                if(!Parse(line,&command,&value)) rx_errors++;
                else if(command==CRANE_ESTOP) {
                    estop_latched=1; stop_pending=1; rx_head=rx_tail=0;
                } else if(command==CRANE_STOP) {
                    stop_pending=1; rx_head=rx_tail=0;
                } else if(!estop_latched && (!stop_pending || command==CRANE_RESET_FAULT || command==CRANE_ITRIP_TEST)) {
                    unsigned next=(rx_head+1u)%RX_COUNT;
                    if(next==rx_tail) {
                        /* Overload invalidates control: latch ESTOP rather than lose STOP. */
                        estop_latched=1; stop_pending=1; rx_head=rx_tail=0; rx_errors++;
                    } else {
                        requests[rx_head]=(Request){command,value,Bridge_PortTick()}; rx_head=next;
                    }
                }
            }
            line_len=0; discard_line=0;
        } else if(!discard_line) {
            if(c=='\0' || (unsigned char)c<32u || line_len>=LINE_SIZE-1u) {
                discard_line=1; line_len=0; rx_errors++;
            } else line[line_len++]=c;
        }
    }
    Bridge_PortUnlock(key);
}
static void ClearInput(void) {
    uint32_t key=Bridge_PortLock();
    rx_head=rx_tail=0;
    line_len=0;
    discard_line=0;
    stop_pending=0;
    Bridge_PortUnlock(key);
}
void Bridge_Init(void) {
    rx_head=rx_tail=0;
    stop_pending=estop_latched=0;
    rx_errors=0;
    line_len=0;
    discard_line=0;
    tx_head=tx_tail=0;
    tx_active=connected=0;
    dropped=seen_errors=sequence=0; reset_wait=0;
    desired=CRANE_STOP; speed=0;
    last_motion=Bridge_PortTick();
    last_radio=last_motion-BRIDGE_RADIO_PERIOD_MS;
    radio_ready=(uint8_t)Bridge_PortRadioInit();
}
void Bridge_Poll(void) {
    uint32_t now=Bridge_PortTick();
    if(!Bridge_PortUsbReady()) {
        if(connected) { ClearInput(); desired=CRANE_STOP; speed=0; reset_wait=0;
            if(!Bridge_PortUsbBusy()) { tx_head=tx_tail=0; tx_active=0; } }
        connected=0;
    } else if(!connected) {
        connected=1; Emit("READY,2\r\n");
        Emit(radio_ready ? "RADIO,ok\r\n" : "ERR,radio_init\r\n");
    }
    uint8_t immediate=0;
    uint32_t key=Bridge_PortLock();
    if(stop_pending) { stop_pending=0; desired=CRANE_STOP; speed=0; immediate=1; }
    if(estop_latched && desired!=CRANE_ESTOP) {
        desired=CRANE_ESTOP; speed=0; immediate=1; reset_wait=0;
        Bridge_PortUnlock(key); if(connected) Emit("STATE,ESTOP_LATCHED\r\n"); key=Bridge_PortLock();
    }
    now=Bridge_PortTick();
    while(rx_tail!=rx_head) {
        Request r=requests[rx_tail]; rx_tail=(rx_tail+1u)%RX_COUNT;
        if(connected && !estop_latched && r.command==CRANE_ITRIP_TEST && desired==CRANE_STOP && !reset_wait && (uint32_t)(now-r.time)<BRIDGE_PC_LEASE_MS) {
            desired=CRANE_ITRIP_TEST; speed=0; immediate=1; rx_tail=rx_head; break;
        }
        if(connected && !estop_latched && r.command==CRANE_RESET_FAULT && desired==CRANE_STOP && !reset_wait && (uint32_t)(now-r.time)<BRIDGE_PC_LEASE_MS) {
            desired=CRANE_RESET_FAULT; speed=0; immediate=1;
            rx_tail=rx_head; /* discard queued movement */
            break;
        }
        if(connected && !estop_latched && !reset_wait && desired!=CRANE_RESET_FAULT && Moving(r.command) &&
           (uint32_t)(now-r.time)<BRIDGE_PC_LEASE_MS) {
            desired=r.command; speed=r.speed; last_motion=r.time; immediate=1;
        }
        /* PING does not extend the movement lease. Idle STOP already polls telemetry. */
    }
    uint32_t errors=rx_errors;
    Bridge_PortUnlock(key);
    if(connected && errors!=seen_errors) {
        seen_errors=errors; Emit("ERR,input_invalid_or_overflow\r\n");
    }
    if(Moving(desired) && (uint32_t)(now-last_motion)>=BRIDGE_PC_LEASE_MS) {
        desired=CRANE_STOP; speed=0; immediate=1;
        if(connected) Emit("STATE,PC_TIMEOUT_STOP\r\n");
    }
    if(radio_ready && (immediate || (uint32_t)(now-last_radio)>=BRIDGE_RADIO_PERIOD_MS)) {
        last_radio=now;
        /* Read emergency flag immediately before sending. A later ISR is handled next poll. */
        key=Bridge_PortLock();
        if(estop_latched) { desired=CRANE_ESTOP; speed=0; }
        else if(stop_pending) { desired=CRANE_STOP; speed=0; stop_pending=0; }
        Bridge_PortUnlock(key);
        CraneCommand c={sequence++,desired,speed}; CraneTelemetry t; uint8_t valid=0;
        if(c.command==CRANE_ITRIP_TEST) { desired=CRANE_STOP; speed=0; }
        if(c.command==CRANE_RESET_FAULT) { reset_seq=c.sequence; reset_started=now; reset_wait=1; desired=CRANE_STOP; speed=0; }
        int result=Bridge_PortRadioSend(&c,&t,&valid);
        if(connected) { char out[TX_SIZE];
            snprintf(out,sizeof(out),"ACK,%lu,%s\r\n",(unsigned long)c.sequence,
                     result==1?"ok":result==0?"fail":"spi_error"); Emit(out);
            if(valid && reset_wait && t.sequence==reset_seq && (t.load_flags & (RESET_ACCEPTED|RESET_REJECTED))) {
                Emit((t.load_flags & RESET_ACCEPTED) ? "STATE,RESET_ACCEPTED\r\n" : "STATE,RESET_REJECTED\r\n"); reset_wait=0;
            }
            if(valid) { snprintf(out,sizeof(out),"TELEM,%lu,%u,%d,%d,%d,%u,%u,%d,%u\r\n",
                (unsigned long)t.sequence,(unsigned)t.status,(int)t.position,(int)t.temperature_x10,
                (int)t.current_ma,(unsigned)t.drive_flags,(unsigned)t.frequency_x10,(int)t.load_centi_kg,(unsigned)t.load_flags); Emit(out); }
        }
        if(result!=1 && Moving(desired)) {
            desired=CRANE_STOP; speed=0; ClearInput();
            /* Send STOP on the very next poll, then resume ordinary period. */
            last_radio=Bridge_PortTick()-BRIDGE_RADIO_PERIOD_MS;
            if(connected) Emit("STATE,RADIO_FAIL_STOP\r\n");
        }
    }
    if(reset_wait && (uint32_t)(now-reset_started)>=500u) { reset_wait=0; if(connected) Emit("STATE,RESET_UNCONFIRMED\r\n"); }
    if(connected) {
        if(dropped && tx_head==tx_tail && !tx_active) {
            char out[TX_SIZE]; snprintf(out,sizeof(out),"WARN,usb_tx_dropped,%lu\r\n",(unsigned long)dropped);
            dropped=0; Emit(out);
        }
        PumpUsb();
    }
}
