#include <assert.h>
#include <stdio.h>
#include "motion_port.h"
#include "hoist_board.h"
#include "three_phase_vfd.h"
#include "driver/gpio.h"
#if CRANE_TROLLEY_BENCH
#include "driver/ledc.h"
static unsigned duty[2];
static uint8_t pb=1u<<LATERAL_FS_BIT;
esp_err_t ledc_timer_config(const ledc_timer_config_t *c){assert(c->freq_hz==5000);return ESP_OK;}
esp_err_t ledc_channel_config(const ledc_channel_config_t *c){assert(c->gpio_num==(c->channel?LATERAL_IN2:LATERAL_IN1));return ESP_OK;}
esp_err_t ledc_set_duty(int m,int c,unsigned d){(void)m; duty[c]=d;return ESP_OK;}
esp_err_t ledc_update_duty(int m,int c){(void)m;(void)c;assert(!duty[0] || !duty[1]);return ESP_OK;}
esp_err_t ledc_stop(int m,int c,int level){(void)m;assert(!level);duty[c]=0;return ESP_OK;}
#endif
static int gpio[49]; static uint8_t pins=1; static bool bus_ok=true,pwm,reverse; static int64_t us;
static bool current_ok=true, current_overload=false, ramp_done=false, ramp_requested=false;
bool hoist_current_ok(bool *overload,bool clear){if(clear && current_ok)current_overload=false;*overload=current_overload;return current_ok;}
int16_t hoist_current_milliamps(void){return current_ok?750:-1;}
esp_err_t vfd_decelerate(bool *complete){ramp_requested=true;*complete=ramp_done;return ESP_OK;}
esp_err_t gpio_set_level(int p,int v){gpio[p]=v;return ESP_OK;}
esp_err_t gpio_set_direction(int p,int d){(void)p;(void)d;return ESP_OK;}
esp_err_t gpio_config(const gpio_config_t *c){assert(c->pin_bit_mask==(1ULL<<HOIST_FAULT));assert(c->pull_up_en==GPIO_PULLUP_ENABLE);return ESP_OK;}
int gpio_get_level(int p){return gpio[p];}
int64_t esp_timer_get_time(void){return us;}
esp_err_t mcp23017_read_port(mcp23017_handle_t *h,mcp23017_port_t p,uint8_t *v){(void)h;(void)p;
#if CRANE_TROLLEY_BENCH
*v=p==MCP23017_PORT_B?pb:pins;
#else
*v=pins;
#endif
return bus_ok?ESP_OK:ESP_FAIL;}
esp_err_t vfd_init(void){return ESP_OK;}
esp_err_t vfd_set(bool r,bool rev,uint16_t s,int64_t n){(void)s;(void)n;if(!r)gpio[HOIST_ITRIP]=1; else assert(!gpio[HOIST_ITRIP]);pwm=r;reverse=rev;return ESP_OK;}
bool vfd_stop_to_idle(void){assert(pwm && !gpio[HOIST_ITRIP]);pwm=false;return true;}
bool vfd_permit_idle(void){if(pwm)return false;gpio[HOIST_ITRIP]=0;return true;}
bool vfd_permit_drive(void){gpio[HOIST_ITRIP]=0;return true;}
uint16_t vfd_command_frequency_x10(void){return pwm?400:0;}
esp_err_t mcp23017_update_outputs(mcp23017_handle_t *h,mcp23017_port_t p,uint8_t mask,uint8_t val){(void)h;(void)p;if(!bus_ok)return ESP_FAIL;pins=(pins&~mask)|(val&mask);return ESP_OK;}
void load_raw_poll(void){}
static int32_t raw_sample=125000;
static bool raw_valid=true;
bool load_raw_get(int32_t *v){*v=raw_sample;return raw_valid;}
static MotionInputs in;
static MotionOutput up={.direction=CRANE_UP,.hoist_enable=true,.hoist_speed=300,.reason=MOTION_REQUESTED};
static MotionOutput down={.direction=CRANE_DOWN,.hoist_enable=true,.hoist_speed=300,.reason=MOTION_REQUESTED};
static MotionOutput stop={.reason=MOTION_STOPPED};
static void cycle(MotionOutput *o){motion_port_read(&in);motion_port_apply(o);}
static void enable(void){
    gpio[HOIST_FAULT]=0; motion_port_brake_session(true); cycle(&stop);
    assert(!in.drive_fault && !in.hoist_ready && gpio[HOIST_ITRIP]);
    motion_port_diag_test();cycle(&stop);
    assert(!gpio[HOIST_ITRIP] && !pwm);
    us+=10000;cycle(&stop);assert(!in.hoist_ready && !gpio[HOIST_ITRIP]);
    gpio[HOIST_FAULT]=1;cycle(&stop);assert(in.hoist_ready && !gpio[HOIST_ITRIP]);
}
static void reset(void){
    gpio[HOIST_FAULT]=0; motion_port_brake_session(true);motion_port_request_reset();cycle(&stop);
    assert(motion_port_reset_accepted() && gpio[HOIST_ITRIP] && !pwm && !in.hoist_ready);
}
int main(void){
    mcp23017_handle_t h={0};assert(motion_port_park()==ESP_OK);assert(motion_port_init(&h)==ESP_OK);
    motion_port_brake_session(true);
    gpio[HOIST_FAULT]=0;cycle(&stop);assert(!in.drive_fault && !in.hoist_ready);
    cycle(&up);assert(!pwm && gpio[HOIST_ITRIP]);
    if(!HOIST_ALLOW_ENABLED_IDLE || !HOIST_DRIVER_READY_TIMEOUT_US){motion_port_diag_test();cycle(&stop);assert(gpio[HOIST_ITRIP]);puts("Unvalidated configuration stays inhibited");return 0;}
    enable();
    for(unsigned i=0;i<200;i++){us+=20000;motion_port_diag_cancel(true);cycle(&stop);assert(!gpio[HOIST_ITRIP] && !pwm && in.hoist_ready);}
    /* Verify the deadline is startup-only, including repeated normal STOP. */
    cycle(&up);assert(pwm && !reverse && !gpio[HOIST_ITRIP]);
    assert(!(pins&(1u<<BRAKE_RELAY_BIT)));
    if(HOIST_BRAKE_BENCH_SEQUENCE){us+=HOIST_BRAKE_PREP_US;cycle(&up);assert(pins&(1u<<BRAKE_RELAY_BIT));us+=HOIST_BRAKE_RELEASE_US;cycle(&up);cycle(&up);}
    CraneTelemetry t={0};motion_port_telemetry(&t);assert(t.load_flags&LOAD_VALID);assert(t.load_flags&LOAD_CALIBRATED);assert(t.load_centi_kg==97);
    raw_sample=64145;motion_port_telemetry(&t);assert(t.load_centi_kg==0);
    raw_sample=357214;motion_port_telemetry(&t);assert(t.load_centi_kg==469);
    raw_sample=0;motion_port_telemetry(&t);assert(t.load_centi_kg==-103);
    raw_valid=false;motion_port_telemetry(&t);assert(!(t.load_flags&LOAD_VALID)&&t.load_centi_kg==LOAD_UNAVAILABLE);raw_valid=true;
    cycle(&stop);assert(pwm && ramp_requested && !gpio[HOIST_ITRIP]);
    ramp_done=true;cycle(&stop);assert(!(pins&(1u<<BRAKE_RELAY_BIT)));
    if(HOIST_BRAKE_BENCH_SEQUENCE){assert(pwm);us+=HOIST_BRAKE_ENGAGE_US;cycle(&stop);}
    assert(!pwm && !gpio[HOIST_ITRIP]);ramp_done=false;
    cycle(&down);assert(pwm && reverse && !gpio[HOIST_ITRIP]);
    if(HOIST_BRAKE_BENCH_SEQUENCE){us+=HOIST_BRAKE_PREP_US;cycle(&down);assert(pins&(1u<<BRAKE_RELAY_BIT));}
    gpio[HOIST_FAULT]=0;cycle(&down);assert(in.drive_fault && !pwm && gpio[HOIST_ITRIP]);assert(!(pins&(1u<<BRAKE_RELAY_BIT)));
    reset();enable();current_ok=false;cycle(&stop);assert(gpio[HOIST_ITRIP] && !pwm);current_ok=true;
    reset();enable();current_overload=true;cycle(&stop);assert(gpio[HOIST_ITRIP]);
    reset();enable();MotionOutput loss={.reason=MOTION_LINK_LOST};cycle(&loss);assert(gpio[HOIST_ITRIP]);
    reset();enable();MotionOutput e={.reason=MOTION_ESTOP};cycle(&e);assert(gpio[HOIST_ITRIP]);
    reset();gpio[HOIST_FAULT]=0;motion_port_diag_test();cycle(&stop);assert(!gpio[HOIST_ITRIP]);us+=HOIST_DRIVER_READY_TIMEOUT_US;cycle(&stop);assert(gpio[HOIST_ITRIP] && !pwm);
    reset();enable();bus_ok=false;cycle(&stop);assert(gpio[HOIST_ITRIP] && !pwm);
#if CRANE_TROLLEY_BENCH
    bus_ok=true;reset();current_ok=false;
    MotionOutput right={.direction=CRANE_RIGHT,.lateral_enable=true,.lateral_speed=1000,.reason=MOTION_REQUESTED};
    MotionOutput left=right; left.direction=CRANE_LEFT;
    cycle(&stop); assert(in.valid);
    pb=0; /* FS LOW while disabled must not prevent the request. */
    motion_port_brake_session(false);cycle(&right);
    assert(in.valid && !duty[0] && !duty[1] && (pins&(1u<<LATERAL_EN_BIT)) && gpio[HOIST_ITRIP]);
    us+=10000;cycle(&right);assert(!duty[0] && !duty[1] && !in.drive_fault);
    pb=1u<<LATERAL_FS_BIT;cycle(&right);
    assert(duty[0]==1023 && !duty[1] && (pins&(1u<<LATERAL_EN_BIT)) && !pwm && !(pins&(1u<<BRAKE_RELAY_BIT)));
    cycle(&right);assert(!in.hoist_ready && gpio[HOIST_ITRIP]);
    current_ok=true;
    cycle(&stop);assert(!duty[0] && !duty[1] && !(pins&(1u<<LATERAL_EN_BIT)));
    cycle(&left);assert(!duty[1]);
    us+=TROLLEY_RESTART_US;motion_port_brake_session(true);cycle(&stop);assert(in.valid);
    motion_port_brake_session(false);cycle(&left);cycle(&left);assert(duty[1]==1023 && !duty[0]);
    pb=0;cycle(&left);assert(in.drive_fault && !duty[0] && !duty[1] && !(pins&(1u<<LATERAL_EN_BIT)) && gpio[HOIST_ITRIP]);
    pb=1u<<LATERAL_FS_BIT;reset();us+=TROLLEY_RESTART_US;enable();cycle(&stop);
    motion_port_brake_session(false);cycle(&right);cycle(&right);assert(duty[0]);
    cycle(&left);assert(!duty[0] && !duty[1] && gpio[HOIST_ITRIP]);
    reset();us+=TROLLEY_RESTART_US;enable();cycle(&stop);
    motion_port_brake_session(false);cycle(&right);cycle(&right);assert(duty[0]);
    cycle(&loss);assert(!duty[0] && !duty[1] && !(pins&(1u<<LATERAL_EN_BIT)) && gpio[HOIST_ITRIP]);
    reset();us+=TROLLEY_RESTART_US;enable();cycle(&stop);
    motion_port_brake_session(false);cycle(&right);cycle(&right);assert(duty[0]);
    cycle(&e);assert(!duty[0] && !duty[1] && !(pins&(1u<<LATERAL_EN_BIT)) && gpio[HOIST_ITRIP]);
    reset();us+=TROLLEY_RESTART_US;motion_port_brake_session(true);cycle(&stop);
    pb=0;motion_port_brake_session(false);cycle(&right);
    assert(!duty[0] && !duty[1] && (pins&(1u<<LATERAL_EN_BIT)));
    us+=TROLLEY_READY_TIMEOUT_US;cycle(&right);
    assert(in.drive_fault && !duty[0] && !duty[1] && !(pins&(1u<<LATERAL_EN_BIT)));
    puts("Independent trolley startup, FS handshake and timeout passed");
    puts("Trolley direction, interlock, cap, STOP, restart, reversal, FS, link loss and ESTOP tests passed");
#endif
    puts("Driver enable handshake and normal stop tests passed");
}
