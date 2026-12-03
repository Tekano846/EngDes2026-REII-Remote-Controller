#include "three_phase_vfd.h"
#include "hoist_board.h"
#include "vfd_ramp.h"
#include "driver/mcpwm_prelude.h"
#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include <math.h>

/* Each generator has its own compare event, so forcing both outputs low
 * also disables the complementary side. Compare spacing inserts dead time. */
/* Waveform parameters from ESP32S3_PWM/main/main.c. */
#define CLOCK_HZ 40000000u
#define PERIOD 2000u
#define PEAK (PERIOD / 2u)
#define GAP 40u /* 1 us compare separation at 40 MHz; scope verify */
#define START_HZ 2.0
#define DUTY_RAMP_START_HZ 3.0
#define CRUISE_HZ 40.0
#define RAMP_INTERVALS 200u
#define RAMP_PERIODS (2u * CLOCK_HZ / PERIOD)
#define THIRD_TURN UINT32_C(0x55555555)
#define TRY(call) ESP_RETURN_ON_ERROR((call), "hoist_pwm", #call)
static mcpwm_cmpr_handle_t cmp[3][2];
static mcpwm_gen_handle_t gen[3][2];
static int16_t sine[256];
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static uint32_t phase;
static uint32_t ramp_step[RAMP_INTERVALS+1];
static int ramp_amplitude[RAMP_INTERVALS+1];
static unsigned elapsed_periods, ramp_index, target_periods;
static bool backwards, decelerating;
static bool running;
static unsigned lease;
static bool expired;
static bool idle_lease;


static bool IRAM_ATTR pwm_tick(mcpwm_timer_handle_t t, const mcpwm_timer_event_data_t *event, void *arg)
{
    (void)t; (void)event; (void)arg;
    portENTER_CRITICAL_ISR(&lock);
    if (!lease) { portEXIT_CRITICAL_ISR(&lock); return false; }
    if (--lease == 0) {
        expired = true;
        gpio_set_level(HOIST_ITRIP, 1);
        portEXIT_CRITICAL_ISR(&lock);
        return false;
    }
    if (idle_lease) { portEXIT_CRITICAL_ISR(&lock); return false; }
    elapsed_periods = vfd_ramp_toward(elapsed_periods, decelerating ? 0u : target_periods);
    ramp_index = vfd_ramp_index(elapsed_periods, RAMP_PERIODS, RAMP_INTERVALS);
    uint32_t step = ramp_step[ramp_index];
    phase += backwards ? 0u-step : step;
    uint32_t angle = phase;
    int scale = ramp_amplitude[ramp_index];
    portEXIT_CRITICAL_ISR(&lock);
    int value[3];
    for (int i = 0; i < 3; ++i) {
        value[i] = sine[angle >> 24];
        angle += THIRD_TURN;
    }
    for (int i = 0; i < 3; ++i) {
        int high = (int)(PEAK / 2u) + value[i] * scale / 32767;
        if (mcpwm_comparator_set_compare_value(cmp[i][0], high) != ESP_OK ||
            mcpwm_comparator_set_compare_value(cmp[i][1], high + GAP) != ESP_OK) {
            portENTER_CRITICAL_ISR(&lock);
            expired = true;
            lease = 0;
            gpio_set_level(HOIST_ITRIP,1);
            portEXIT_CRITICAL_ISR(&lock);
            break;
        }
    }
    return false;
}

esp_err_t vfd_init(void)
{
    const int pins[3][2] = {{HOIST_UH,HOIST_UL},{HOIST_VH,HOIST_VL},{HOIST_WH,HOIST_WL}};
    for (unsigned i=0; i<256; ++i)
        sine[i] = (int16_t)lrint(32767.0 * sin(6.283185307179586*i/256.0));
    for (unsigned i=0; i<=RAMP_INTERVALS; ++i) {
        double hz = START_HZ + (CRUISE_HZ-START_HZ)*i/RAMP_INTERVALS;
        double half_range = 0.10 + 0.35*fmax(0.0,hz-DUTY_RAMP_START_HZ)
                                          /(CRUISE_HZ-DUTY_RAMP_START_HZ);
        ramp_amplitude[i] = (int)lrint(PEAK*half_range);
        ramp_step[i] = (uint32_t)(4294967296.0*hz*PERIOD/CLOCK_HZ);
    }
    mcpwm_timer_handle_t timer;
    mcpwm_timer_config_t tc = {.group_id=0, .clk_src=MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz=CLOCK_HZ, .period_ticks=PERIOD, .count_mode=MCPWM_TIMER_COUNT_MODE_UP_DOWN};
    TRY(mcpwm_new_timer(&tc, &timer));
    for (int i = 0; i < 3; ++i) {
        mcpwm_oper_handle_t op;
        mcpwm_operator_config_t oc = {.group_id=0};
        TRY(mcpwm_new_operator(&oc,&op));
        TRY(mcpwm_operator_connect_timer(op,timer));
        for (int j = 0; j < 2; ++j) {
            mcpwm_comparator_config_t cc = {.flags.update_cmp_on_tez=true};
            TRY(mcpwm_new_comparator(op,&cc,&cmp[i][j]));
            TRY(mcpwm_comparator_set_compare_value(cmp[i][j], PEAK/2 + (j ? GAP : 0u)));
            mcpwm_generator_config_t gc = {.gen_gpio_num=pins[i][j]};
            TRY(mcpwm_new_generator(op,&gc,&gen[i][j]));
            TRY(mcpwm_generator_set_force_level(gen[i][j],0,true));
            mcpwm_generator_action_t up = j ? MCPWM_GEN_ACTION_HIGH : MCPWM_GEN_ACTION_LOW;
            mcpwm_generator_action_t down = j ? MCPWM_GEN_ACTION_LOW : MCPWM_GEN_ACTION_HIGH;
            TRY(mcpwm_generator_set_action_on_compare_event(gen[i][j],
                MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,cmp[i][j],up)));
            TRY(mcpwm_generator_set_action_on_compare_event(gen[i][j],
                MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_DOWN,cmp[i][j],down)));
        }
    }
    mcpwm_timer_event_callbacks_t cb = {.on_empty=pwm_tick};
    TRY(mcpwm_timer_register_event_callbacks(timer,&cb,NULL));
    TRY(mcpwm_timer_enable(timer));
    return mcpwm_timer_start_stop(timer,MCPWM_TIMER_START_NO_STOP);
}

esp_err_t vfd_set(bool run, bool reverse, uint16_t speed, int64_t now)
{
    (void)now;
    if (run && (speed == 0 || speed > 1000u)) {
        gpio_set_level(HOIST_ITRIP,1);
        return ESP_ERR_INVALID_ARG;
    }
    if (!run) {
        TRY(gpio_set_level(HOIST_ITRIP,1));
    }
    portENTER_CRITICAL(&lock);
    bool stale = expired;
    if (run && idle_lease) {
        if (!lease || stale || gpio_get_level(HOIST_ITRIP)) { portEXIT_CRITICAL(&lock); return ESP_FAIL; }
        idle_lease=false;
    }
    bool reverse_live = run && running && reverse != backwards;
    if (!run) {
        lease = 0; expired = false; idle_lease=false; phase = 0; decelerating = false;
        elapsed_periods = 0; ramp_index = 0; target_periods = 0;
    } else if (!stale && !reverse_live) {
        if (!running) {
            phase = 0; elapsed_periods = 0; ramp_index = 0;
            backwards = reverse; decelerating = false;
        }
        target_periods = vfd_target_position(speed, RAMP_PERIODS);
        lease = CLOCK_HZ / PERIOD / 5u;
    }
    portEXIT_CRITICAL(&lock);
    if (run && (stale || reverse_live)) {
        gpio_set_level(HOIST_ITRIP,1);
        return stale ? ESP_ERR_TIMEOUT : ESP_ERR_INVALID_STATE;
    }
    if (running != run) {
        /* Leave the stop path available after a partial generator update. */
        running = true;
        for (int i=0;i<3;++i)
            for (int j=0;j<2;++j)
                TRY(mcpwm_generator_set_force_level(gen[i][j],run ? -1 : 0,true));
        running = run;
    }
    return ESP_OK;
}

uint16_t vfd_command_frequency_x10(void)
{
    portENTER_CRITICAL(&lock);
    unsigned index = ramp_index;
    bool active = running && !expired && lease;
    portEXIT_CRITICAL(&lock);
    return active ? (uint16_t)lround(10.0*(START_HZ + (CRUISE_HZ-START_HZ)*index/RAMP_INTERVALS)) : 0;
}

/* Serialize the one-time release with the PWM lease ISR. Never clear a lease trip. */
bool vfd_permit_drive(void) {
    portENTER_CRITICAL(&lock);
    bool ok = running && lease && !expired;
    if (ok) ok = gpio_set_level(HOIST_ITRIP,0)==ESP_OK;
    portEXIT_CRITICAL(&lock);
    return ok;
}

/* Called only by the control task. Preserve phase and direction; ISR ramps down
 * at the same slope as acceleration. Never renew an expired lease. */
esp_err_t vfd_decelerate(bool *complete)
{
    portENTER_CRITICAL(&lock);
    bool ok = running && lease && !expired;
    if (ok) { decelerating = true; lease = CLOCK_HZ / PERIOD / 5u; }
    *complete = ok && elapsed_periods == 0;
    portEXIT_CRITICAL(&lock);
    if (!ok) { gpio_set_level(HOIST_ITRIP,1); return ESP_ERR_TIMEOUT; }
    return ESP_OK;
}

bool vfd_permit_idle(void) {
    portENTER_CRITICAL(&lock);
    bool ok = !running && !expired;
    if (ok && idle_lease && gpio_get_level(HOIST_ITRIP)) ok=false;
    if (ok) {
        lease = CLOCK_HZ / PERIOD / 5u;
        if (!idle_lease) ok = gpio_set_level(HOIST_ITRIP,0)==ESP_OK;
        idle_lease=ok;
    }
    portEXIT_CRITICAL(&lock);
    if (!ok) gpio_set_level(HOIST_ITRIP,1);
    return ok;
}

/* Normal stop only: keep the live lease and ITRIP LOW while forcing PWM off.
 * An expired lease is never renewed by this transition. */
bool vfd_stop_to_idle(void) {
    portENTER_CRITICAL(&lock);
    bool ok=running && lease && !expired && !gpio_get_level(HOIST_ITRIP);
    if(ok) { idle_lease=true; lease=CLOCK_HZ/PERIOD/5u; }
    portEXIT_CRITICAL(&lock);
    if(!ok) return false;
    for(int i=0;i<3;++i) for(int j=0;j<2;++j)
        if(mcpwm_generator_set_force_level(gen[i][j],0,true)!=ESP_OK) {
            gpio_set_level(HOIST_ITRIP,1); return false;
        }
    portENTER_CRITICAL(&lock);
    ok=lease && !expired && !gpio_get_level(HOIST_ITRIP);
    if(ok) { running=false; decelerating=false; phase=0; elapsed_periods=0; ramp_index=0; target_periods=0; }
    portEXIT_CRITICAL(&lock);
    return ok;
}
