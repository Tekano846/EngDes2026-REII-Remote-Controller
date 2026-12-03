#ifndef CRANE_PROTOCOL_H
#define CRANE_PROTOCOL_H
#include <stdint.h>
#include <stddef.h>
/* Extended telemetry: 8-byte commands unchanged; 10/16-byte legacy telemetry accepted. */
enum { CRANE_HEARTBEAT=0, CRANE_UP=1, CRANE_DOWN=2, CRANE_LEFT=3,
       CRANE_RIGHT=4, CRANE_ESTOP=5, CRANE_STOP=6, CRANE_RESET_FAULT=7, CRANE_ITRIP_TEST=8 };
enum { CRANE_CMD_SIZE=8, CRANE_TELEM_SIZE=20, CRANE_MAX_SPEED=1000 };
typedef struct { uint32_t sequence; uint8_t command; int16_t setpoint; } CraneCommand;
enum { DRIVE_PWM=1, DRIVE_ENABLE=2, DRIVE_TRIP=4, DRIVE_ITRIP=8,
       DRIVE_FAULT=16, DRIVE_FAULT_LATCH=32, DRIVE_OVERLOAD=64,
       DRIVE_UPPER_OPEN=128, DRIVE_LOWER_OPEN=256, DRIVE_INPUTS_VALID=512,
       DRIVE_INITIALIZED=1024, DRIVE_LATERAL_MODE=2048, DRIVE_LATERAL_PWM=4096, DRIVE_LATERAL_FAULT=8192, DRIVE_LATERAL_READY=16384, DRIVE_DECEL=32768 };
enum { LOAD_CONFIGURED=1, LOAD_CALIBRATED=2, LOAD_VALID=4, LOAD_OVERLOAD=8,
       LOAD_SENSOR_FAULT=16, LOAD_SNATCH=32, BRAKE_CONFIGURED=64,
       BRAKE_RELEASE_COMMAND=128, LOAD_WARNING=256, HOIST_SCOPE_ONLY=512, LOAD_SCOPE_BYPASS=1024, HOIST_MOTOR_TEST=2048, HOIST_BRAKE_TEST=4096, RESET_ACCEPTED=8192, RESET_REJECTED=16384, ITRIP_DIAGNOSTIC=32768 };
#define LOAD_UNAVAILABLE INT16_MIN
/* load_centi_kg: signed 0.01 kg if calibrated; otherwise signed raw/1024 for this bench profile. Brake flag describes command, not position. */
typedef struct { uint32_t sequence; uint8_t status; int16_t position; int16_t temperature_x10; int16_t current_ma; uint16_t drive_flags, frequency_x10; int16_t load_centi_kg; uint16_t load_flags; } CraneTelemetry;
static inline uint8_t Crane_Crc8(const uint8_t *p, size_t n) {
    uint8_t crc=0;
    while(n--) { crc^=*p++; for(unsigned i=0;i<8;i++)
        crc=(uint8_t)((crc & 0x80u) ? ((unsigned)crc<<1)^0x07u : (unsigned)crc<<1); }
    return crc;
}
static inline void Crane_Put16(uint8_t *p,uint16_t v) { p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); }
static inline void Crane_Put32(uint8_t *p,uint32_t v) { for(unsigned i=0;i<4;i++) p[i]=(uint8_t)(v>>(8*i)); }
static inline uint16_t Crane_Get16(const uint8_t *p) { return (uint16_t)((uint16_t)p[0]|((uint16_t)p[1]<<8)); }
static inline int16_t Crane_GetSigned16(const uint8_t *p) {
    uint16_t v=Crane_Get16(p); return (int16_t)((int32_t)v-((v & 0x8000u)?65536:0));
}
static inline uint32_t Crane_Get32(const uint8_t *p) {
    return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);
}
static inline void Crane_EncodeCommand(uint8_t *p,const CraneCommand *c) {
    Crane_Put32(p,c->sequence); p[4]=c->command; Crane_Put16(p+5,(uint16_t)c->setpoint); p[7]=Crane_Crc8(p,7);
}
static inline int Crane_DecodeCommand(CraneCommand *c,const uint8_t *p,size_t n) {
    if(n!=CRANE_CMD_SIZE || p[7]!=Crane_Crc8(p,7) || p[4]>CRANE_ITRIP_TEST) return 0;
    c->sequence=Crane_Get32(p); c->command=p[4]; c->setpoint=Crane_GetSigned16(p+5);
    return c->setpoint>=0 && c->setpoint<=CRANE_MAX_SPEED &&
        ((c->command>=CRANE_UP && c->command<=CRANE_RIGHT) || c->setpoint==0);
}
static inline void Crane_EncodeTelemetry(uint8_t *p,const CraneTelemetry *t) {
    Crane_Put32(p,t->sequence); p[4]=t->status; Crane_Put16(p+5,(uint16_t)t->position);
    Crane_Put16(p+7,(uint16_t)t->temperature_x10); Crane_Put16(p+9,(uint16_t)t->current_ma);
    Crane_Put16(p+11,t->drive_flags); Crane_Put16(p+13,t->frequency_x10);
    Crane_Put16(p+15,(uint16_t)t->load_centi_kg); Crane_Put16(p+17,t->load_flags);
    p[19]=Crane_Crc8(p,19);
}
static inline int Crane_DecodeTelemetry(CraneTelemetry *t,const uint8_t *p,size_t n) {
    if((n!=10 && n!=16 && n!=CRANE_TELEM_SIZE) || p[n-1]!=Crane_Crc8(p,n-1) || p[4]>2) return 0;
    t->sequence=Crane_Get32(p); t->status=p[4]; t->position=Crane_GetSigned16(p+5);
    t->temperature_x10=Crane_GetSigned16(p+7);
    t->current_ma=n==10 ? -1 : Crane_GetSigned16(p+9);
    t->drive_flags=n==10 ? 0 : Crane_Get16(p+11);
    t->frequency_x10=n==10 ? 0 : Crane_Get16(p+13);
    t->load_centi_kg=n==CRANE_TELEM_SIZE ? Crane_GetSigned16(p+15) : LOAD_UNAVAILABLE;
    t->load_flags=n==CRANE_TELEM_SIZE ? Crane_Get16(p+17) : 0;
    return 1;
}
#endif
