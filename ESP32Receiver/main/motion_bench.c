/* Detached motor bench only. Independent hardware inhibit required. */
#include "motion_port.h"
#include "motion_profiles.h"
#include "hoist_board.h"
#include "hoist_current.h"
#include "load_raw.h"
#include "three_phase_vfd.h"
#include "driver/gpio.h"
#if CRANE_TROLLEY_BENCH
#include "driver/ledc.h"
#endif
#include "esp_check.h"
#include "esp_timer.h"
#include "esp_log.h"
#define TRY(call) ESP_RETURN_ON_ERROR((call),"motor_bench",#call)
typedef enum { DISABLED, ENABLING, READY, BRAKE_PREP, BRAKE_RELEASING, MOVING, DECELERATING, BRAKE_ENGAGING, TRIPPED } DriveState;
static DriveState state;
static mcp23017_handle_t *io;
static bool initialized, stop_session, inputs_valid, fault_active, fault_latched;
static bool current_fresh, overload, reset_requested, reset_accepted, enable_requested;
static uint8_t direction;
static int64_t enable_deadline, brake_deadline;
static bool brake_released;
#define BRAKE_MASK (1u<<BRAKE_RELAY_BIT)
#if CRANE_TROLLEY_BENCH
static bool trolley_running, trolley_enabling, trolley_fs_ok, trolley_stop_required;
static int64_t trolley_enable_deadline;
static int64_t trolley_restart_at;
static uint8_t trolley_direction;
#define TROLLEY_MASK (1u<<LATERAL_EN_BIT)
static bool trolley_pwm(unsigned ch, unsigned duty) {
    return ledc_set_duty(LEDC_LOW_SPEED_MODE,ch,duty)==ESP_OK &&
           ledc_update_duty(LEDC_LOW_SPEED_MODE,ch)==ESP_OK;
}
static bool trolley_stop(void) {
    /* Stop both outputs even if one fails. EN must also go LOW. */
    bool a=ledc_stop(LEDC_LOW_SPEED_MODE,LEDC_CHANNEL_0,0)==ESP_OK;
    bool b=ledc_stop(LEDC_LOW_SPEED_MODE,LEDC_CHANNEL_1,0)==ESP_OK;
    bool c=mcp23017_update_outputs(io,MCP23017_PORT_A,TROLLEY_MASK,0)==ESP_OK;
    if(trolley_running || trolley_enabling) trolley_restart_at=esp_timer_get_time()+TROLLEY_RESTART_US;
    trolley_running=false; trolley_enabling=false;
    return a && b && c;
}
static esp_err_t trolley_init(void) {
    ledc_timer_config_t timer={.speed_mode=LEDC_LOW_SPEED_MODE,.duty_resolution=LEDC_TIMER_10_BIT,.timer_num=LEDC_TIMER_0,.freq_hz=TROLLEY_PWM_HZ,.clk_cfg=LEDC_AUTO_CLK};
    TRY(ledc_timer_config(&timer));
    const int pins[]={LATERAL_IN1,LATERAL_IN2};
    for(unsigned i=0;i<2;i++) {
        ledc_channel_config_t c={.gpio_num=pins[i],.speed_mode=LEDC_LOW_SPEED_MODE,.channel=i,.timer_sel=LEDC_TIMER_0,.duty=0,.hpoint=0};
        TRY(ledc_channel_config(&c));
    }
    return trolley_stop()?ESP_OK:ESP_FAIL;
}
#endif
static bool brake_set(bool release) {
    if(!io) return !release;
    if(release==brake_released) return true;
    if(mcp23017_update_outputs(io,MCP23017_PORT_A,BRAKE_MASK,release?BRAKE_MASK:0)!=ESP_OK)return false;
    uint8_t p=0;
    if(mcp23017_read_port(io,MCP23017_PORT_A,&p)!=ESP_OK || !!(p&BRAKE_MASK)!=release)return false;
    brake_released=release; return true;
}
static bool driver_fault_active(void) { return gpio_get_level(HOIST_FAULT) == 0; }
static bool enabled(void) { return state==ENABLING || state==READY || state==BRAKE_PREP || state==BRAKE_RELEASING || state==MOVING || state==DECELERATING || state==BRAKE_ENGAGING; }
static void inhibit(bool latch)
{
    gpio_set_level(HOIST_ITRIP,1);
#if CRANE_TROLLEY_BENCH
    if(initialized && !trolley_stop()) latch=true;
    trolley_stop_required=true;
#endif
    if(io) { if(mcp23017_update_outputs(io,MCP23017_PORT_A,BRAKE_MASK,0)!=ESP_OK) latch=true; }
    brake_released=false;
    if(initialized && vfd_set(false,false,0,0)!=ESP_OK) { fault_latched=true; latch=true; }
    state=latch ? TRIPPED : DISABLED;
    enable_requested=false;
}
/* The radio command is a request, never a direct GPIO override. */
void bench_diag_test(void) { enable_requested=true; }
/* STOP is normal; subsequent commands must not cancel the enable latch. */
void bench_diag_cancel(void) { }
esp_err_t bench_park(void)
{
    TRY(gpio_set_level(HOIST_ITRIP,1));
    TRY(gpio_set_direction(HOIST_ITRIP,GPIO_MODE_INPUT_OUTPUT));
    const int pins[]={HOIST_UH,HOIST_VH,HOIST_WH,HOIST_UL,HOIST_VL,HOIST_WL,LATERAL_IN1,LATERAL_IN2};
    for(unsigned i=0;i<sizeof(pins)/sizeof(pins[0]);i++) {
        TRY(gpio_set_level(pins[i],0)); TRY(gpio_set_direction(pins[i],GPIO_MODE_OUTPUT));
    }
    return ESP_OK;
}
esp_err_t bench_init(mcp23017_handle_t *expander)
{
    io=expander;
    gpio_config_t cfg={.pin_bit_mask=1ULL<<HOIST_FAULT,.mode=GPIO_MODE_INPUT,.pull_up_en=GPIO_PULLUP_ENABLE};
    TRY(gpio_config(&cfg));
    TRY(vfd_init());
#if CRANE_TROLLEY_BENCH
    TRY(trolley_init());
#endif
    initialized=true;
    return ESP_OK;
}
void bench_brake_session(bool permit) { stop_session=permit; }
void bench_request_reset(void) { reset_requested=true; reset_accepted=false; }
bool bench_reset_accepted(void) { return reset_accepted; }
void bench_read(MotionInputs *in)
{
    *in=(MotionInputs){0};
    bool reset=reset_requested; reset_requested=false;
    if(!initialized)return;
    load_raw_poll();
    uint8_t p=0;
    inputs_valid=mcp23017_read_port(io,MCP23017_PORT_A,&p)==ESP_OK;
    bool unsafe=!inputs_valid || (!!(p&BRAKE_MASK)!=brake_released);
#if CRANE_TROLLEY_BENCH
    uint8_t pb=0;
    trolley_fs_ok=mcp23017_read_port(io,MCP23017_PORT_B,&pb)==ESP_OK && !!(pb&(1u<<LATERAL_FS_BIT));
    unsafe |= (!!(p&TROLLEY_MASK)!=(trolley_running || trolley_enabling)) || (trolley_running && !trolley_fs_ok);
    if(trolley_enabling && esp_timer_get_time()>=trolley_enable_deadline && !trolley_fs_ok) unsafe=true;
    if(stop_session && !trolley_running && !trolley_enabling && esp_timer_get_time()>=trolley_restart_at) trolley_stop_required=false;
#else
    unsafe |= !!(p&(1u<<LATERAL_EN_BIT));
#endif
    bool inhibited=gpio_get_level(HOIST_ITRIP)!=0;
    /* While inhibited the driver intentionally reports LOW. It is not a
       clearance of its independent internal faults; readiness must be proven
       again on the next deliberate enable request, with PWM forced off. */
    bool reset_ok=reset && state==TRIPPED && stop_session && inhibited && !unsafe;
    current_fresh=hoist_current_ok(&overload,reset_ok);
    fault_active=enabled() && state!=ENABLING && driver_fault_active();
    if(unsafe || overload || (enabled() && (!current_fresh || inhibited || fault_active))) {
        fault_latched=true; inhibit(true);
    }
    if(reset_ok && current_fresh && !overload && !unsafe) {
        fault_latched=false; fault_active=false; state=DISABLED; reset_accepted=true;
        enable_requested=false;
    }
    if(state==ENABLING) {
        if(esp_timer_get_time()>=enable_deadline) {
            ESP_LOGW("motor_bench", "Driver readiness timeout: FAULT did not clear in time");
            fault_latched=true; inhibit(true);
        } else if(!driver_fault_active()) {
            state=READY;
            ESP_LOGI("motor_bench", "Driver ready: FAULT HIGH; ITRIP stays LOW");
        }
    }
    in->hoist_ready=(state==READY || state==BRAKE_PREP || state==BRAKE_RELEASING || state==MOVING) && !fault_latched && !fault_active && current_fresh && !overload && !unsafe;
    #if CRANE_TROLLEY_BENCH
    in->valid=(state==DISABLED || state==READY) && !brake_released && !trolley_stop_required && !unsafe && !overload && !fault_latched && !fault_active && esp_timer_get_time()>=trolley_restart_at;
    if(trolley_running || trolley_enabling || esp_timer_get_time()<trolley_restart_at) in->hoist_ready=false;
#endif
    in->drive_fault=state==TRIPPED || fault_latched || unsafe || overload || fault_active;
}
void bench_apply(const MotionOutput *out)
{
    if(!initialized)return;
    if(out->reason==MOTION_ESTOP || out->reason==MOTION_LINK_LOST || out->reason==MOTION_DRIVE_FAULT || out->reason==MOTION_REVERSING) {
        inhibit(true); return;
    }
    current_fresh=hoist_current_ok(&overload,false);
    if(enabled() && (!inputs_valid || !current_fresh || overload || gpio_get_level(HOIST_ITRIP) || (state!=ENABLING && driver_fault_active()))) {
        fault_latched=true; inhibit(true); return;
    }
#if CRANE_TROLLEY_BENCH
    bool lateral_request=out->direction==CRANE_LEFT || out->direction==CRANE_RIGHT;
    if((trolley_running || trolley_enabling) && (!out->lateral_enable || !lateral_request || out->direction!=trolley_direction)) {
        if(!trolley_stop()) {fault_latched=true;inhibit(true);return;}
        trolley_stop_required=true;
        if(out->reason!=MOTION_STOPPED) {inhibit(true);return;}
        return;
    }
    if(lateral_request && out->lateral_enable) {
        if((state!=READY && state!=DISABLED) || brake_released || !inputs_valid || fault_latched || overload || trolley_stop_required || esp_timer_get_time()<trolley_restart_at) {
            trolley_stop_required=true;
            if(state!=READY && state!=DISABLED) inhibit(true);
            return;
        }
        /* FS may be LOW while disabled. Enable with both PWM outputs off,
           then require fresh healthy FS before applying motor effort. */
        if(!trolley_running && !trolley_enabling) {
            if(!trolley_pwm(LEDC_CHANNEL_0,0) || !trolley_pwm(LEDC_CHANNEL_1,0) ||
               mcp23017_update_outputs(io,MCP23017_PORT_A,TROLLEY_MASK,TROLLEY_MASK)!=ESP_OK) {
                fault_latched=true; inhibit(true); return;
            }
            trolley_enabling=true; trolley_direction=out->direction;
            trolley_enable_deadline=esp_timer_get_time()+TROLLEY_READY_TIMEOUT_US;
            return;
        }
        if(trolley_enabling) {
            if(!trolley_fs_ok) return;
            trolley_enabling=false; trolley_running=true;
        }
        unsigned cap=TROLLEY_MAX_DUTY_PERCENT*1023u/100u;
        unsigned duty=(unsigned)out->lateral_speed*cap/1000u;
        if(duty>cap)duty=cap;
        unsigned active=out->direction==CRANE_RIGHT?LEDC_CHANNEL_0:LEDC_CHANNEL_1;
        unsigned inactive=active==LEDC_CHANNEL_0?LEDC_CHANNEL_1:LEDC_CHANNEL_0;
        if(!trolley_pwm(inactive,0) || !trolley_pwm(active,duty)) {
            fault_latched=true;inhibit(true);return;
        }
        trolley_running=true; trolley_direction=out->direction; return;
    }
    if(out->reason==MOTION_INPUTS_UNKNOWN && (state==READY || state==DISABLED)) trolley_stop_required=true;
#endif
    if(state==TRIPPED) { enable_requested=false; return; }
    if(state==DISABLED) {
        bool request=enable_requested; enable_requested=false;
        if(request && HOIST_ALLOW_ENABLED_IDLE && HOIST_DRIVER_READY_TIMEOUT_US>0 && stop_session && out->reason==MOTION_STOPPED && inputs_valid && current_fresh && !overload && !fault_latched) {
            if(!vfd_permit_idle()) { fault_latched=true; inhibit(true); return; }
            state=ENABLING; enable_deadline=esp_timer_get_time()+HOIST_DRIVER_READY_TIMEOUT_US;
            ESP_LOGI("motor_bench", "Enable accepted: ITRIP LOW, PWM OFF, checking FAULT");
        } else if(request) {
            ESP_LOGW("motor_bench", "Enable rejected: check STOP session, configuration, current and input guards");
        }
        return;
    }
    enable_requested=false;
    if(state==ENABLING || state==READY) {
        if(!vfd_permit_idle()) { fault_latched=true; inhibit(true); return; }
        if(state==ENABLING) {
            if(out->reason!=MOTION_STOPPED || esp_timer_get_time()>=enable_deadline) { fault_latched=true; inhibit(true); }
            return;
        }
    }
    bool run=out->hoist_enable && (out->direction==CRANE_UP || out->direction==CRANE_DOWN);
    int64_t now=esp_timer_get_time();
    if(state==BRAKE_PREP || state==BRAKE_RELEASING) {
        if(run && direction!=out->direction) { inhibit(true); return; }
        if(!run) { if(out->reason!=MOTION_STOPPED) {inhibit(true);return;} state=DECELERATING; }
        else {
            if(vfd_set(true,direction==CRANE_DOWN,50,now)!=ESP_OK) {inhibit(true);return;}
            if(now>=brake_deadline) {
                if(state==BRAKE_PREP) {
                    if(!brake_set(true)) {fault_latched=true;inhibit(true);return;}
                    state=BRAKE_RELEASING; brake_deadline=now+HOIST_BRAKE_RELEASE_US;
                } else state=MOVING;
            }
            return;
        }
    }
    if(state==BRAKE_ENGAGING) {
        if(run || out->reason!=MOTION_STOPPED) {inhibit(true);return;}
        bool complete=false;
        if(vfd_decelerate(&complete)!=ESP_OK || !complete) {inhibit(true);return;}
        if(now>=brake_deadline) {
            if(!vfd_stop_to_idle()) {fault_latched=true;inhibit(true);return;}
            state=READY;
        }
        return;
    }
    if(state==MOVING || state==DECELERATING) {
        if(state==DECELERATING || !run || direction!=out->direction) {
            if(run || out->reason!=MOTION_STOPPED) { inhibit(true); return; }
            state=DECELERATING;
            bool complete=false;
            if(vfd_decelerate(&complete)!=ESP_OK) { fault_latched=true; inhibit(true); return; }
            if(complete) {
                if(HOIST_BRAKE_BENCH_SEQUENCE) {
                    if(!brake_set(false)) {fault_latched=true;inhibit(true);return;}
                    state=BRAKE_ENGAGING; brake_deadline=now+HOIST_BRAKE_ENGAGE_US;
                } else {
                    if(!vfd_stop_to_idle()) { fault_latched=true; inhibit(true); return; }
                    state=READY;
                }
            }
            return;
        }
    }
    if(!run) return;
    if(state==READY) {
        direction=out->direction;
        if(HOIST_BRAKE_BENCH_SEQUENCE) {
            if(vfd_set(true,direction==CRANE_DOWN,50,now)!=ESP_OK) {inhibit(true);return;}
            state=BRAKE_PREP; brake_deadline=now+HOIST_BRAKE_PREP_US; return;
        }
    }
    if(vfd_set(true,direction==CRANE_DOWN,out->hoist_speed,now)!=ESP_OK) {
        fault_latched=true; inhibit(true); return;
    }
    state=MOVING;
}
void bench_telemetry(CraneTelemetry *t)
{
    t->load_centi_kg=LOAD_UNAVAILABLE;
    t->load_flags=HOIST_MOTOR_TEST|LOAD_SCOPE_BYPASS|LOAD_CONFIGURED|BRAKE_CONFIGURED;
    int32_t raw;
    if(load_raw_get(&raw)) {
        /* Convert full-resolution ADC counts before telemetry quantization. */
        double centi = ((double)raw - LOAD_OFFSET_RAW) * 100.0 / LOAD_SCALE_FACTOR;
        if (centi >= -32767.0 && centi <= 32767.0) {
            t->load_centi_kg = (int16_t)(centi + (centi < 0 ? -0.5 : 0.5));
            t->load_flags |= LOAD_VALID | LOAD_CALIBRATED;
        }
    }
    if(brake_released)t->load_flags|=BRAKE_RELEASE_COMMAND;
    t->current_ma=hoist_current_milliamps();
    if(!initialized)return;
    uint16_t f=DRIVE_INITIALIZED;
    if(state==BRAKE_PREP || state==BRAKE_RELEASING || state==MOVING || state==DECELERATING || state==BRAKE_ENGAGING) f|=DRIVE_PWM;
    if(state==READY || state==BRAKE_PREP || state==BRAKE_RELEASING || state==MOVING || state==DECELERATING || state==BRAKE_ENGAGING) f|=DRIVE_ENABLE;
    if(state==TRIPPED) f|=DRIVE_TRIP;
    if(gpio_get_level(HOIST_ITRIP)) f|=DRIVE_ITRIP;
    if(fault_latched) f|=DRIVE_FAULT_LATCH;
    if(overload) f|=DRIVE_OVERLOAD;
    if(state==DECELERATING || state==BRAKE_ENGAGING) f|=DRIVE_DECEL;
    if(inputs_valid) {f|=DRIVE_INPUTS_VALID; if(fault_active) f|=DRIVE_FAULT;}
#if CRANE_TROLLEY_BENCH
    if(trolley_running) f|=DRIVE_LATERAL_PWM;
    if((state==READY || state==DISABLED) && !brake_released && !trolley_stop_required && !fault_latched && !fault_active && !overload && inputs_valid && esp_timer_get_time()>=trolley_restart_at) f|=DRIVE_LATERAL_READY;
    if(trolley_running && !trolley_fs_ok) f|=DRIVE_LATERAL_FAULT;
#endif
    t->drive_flags=f;
    t->frequency_x10=vfd_command_frequency_x10();
}
