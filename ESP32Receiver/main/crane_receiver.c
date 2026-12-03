#include "crane_receiver.h"
#include "nrf_receiver.h"
#include "receiver_state.h"
#include "motion_port.h"
#include "status_led.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <limits.h>
#include <math.h>
static const char *TAG = "receiver";
static portMUX_TYPE sensor_lock = portMUX_INITIALIZER_UNLOCKED;
static int16_t temperature_x10 = INT16_MIN;
static uint32_t temperature_time;
static bool temperature_valid;
static uint16_t reset_result;
static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }
/* Diagnostic timing uses the same monotonic clock as the timeout check.
 * Preserve the existing millisecond threshold and check locations. Log only
 * after the normal motion output has been applied. */
typedef struct { int64_t accepted_us, detected_us; uint32_t sequence; bool pending; } VerifyTimeout;
static bool check_timeout(ReceiverState *state, VerifyTimeout *v)
{
    int64_t stamp=esp_timer_get_time();
    if (!receiver_state_tick(state,(uint32_t)(stamp/1000))) return false;
    v->detected_us=stamp; v->sequence=state->request.sequence; v->pending=true;
    return true;
}
static void report_timeout(VerifyTimeout *v)
{
    if (!v->pending) return;
    v->pending=false;
    ESP_LOGI(TAG,"VERIFY_D13,%lu,%lld,%lld,%lld", (unsigned long)v->sequence,
        (long long)v->accepted_us,(long long)v->detected_us,
        (long long)(v->detected_us-v->accepted_us));
}
void crane_receiver_temperature(float temperature_c)
{
    if (!isfinite(temperature_c) || temperature_c < -50 || temperature_c > 150) return;
    portENTER_CRITICAL(&sensor_lock);
    temperature_x10 = (int16_t)lroundf(temperature_c * 10);
    temperature_time = now_ms();
    temperature_valid = true;
    portEXIT_CRITICAL(&sensor_lock);
}
static CraneTelemetry telemetry(const ReceiverState *state)
{
    CraneTelemetry t = {
        .sequence = state->request.sequence,
        .status = receiver_state_status(state),
        .position = INT16_MIN, /* No calibrated crane position available. */
        .temperature_x10 = INT16_MIN
    };
    portENTER_CRITICAL(&sensor_lock);
    if (temperature_valid && (uint32_t)(now_ms() - temperature_time) < 3000u)
        t.temperature_x10 = temperature_x10;
    portEXIT_CRITICAL(&sensor_lock);
    motion_port_telemetry(&t);
    status_led_update(t.drive_flags);
    t.load_flags |= reset_result;
    return t;
}
/* Radio telemetry reports the request; actual motion requires separate feedback. */
static void report_request(const ReceiverState *state)
{
    static const char *names[] = {"HEARTBEAT","UP","DOWN","LEFT","RIGHT","ESTOP","STOP","RESET_FAULT","ITRIP_TEST"};
    ESP_LOGI(TAG, "command=%s speed=%d sequence=%lu status=%u",
        names[state->request.command], (int)state->request.setpoint,
        (unsigned long)state->request.sequence, receiver_state_status(state));
}
static void receiver_task(void *arg)
{
    (void)arg;
    ReceiverState state;
    VerifyTimeout verification={0};
    receiver_state_init(&state);
    MotionControl motion;
    MotionInputs inputs;
    motion_init(&motion, now_ms());
    motion_port_apply(&motion.output);
    CraneTelemetry t = telemetry(&state);
    esp_err_t err = nrf_receiver_set_ack(&t);
    uint32_t last_ack_update = now_ms();
    while (err == ESP_OK) {
        bool changed = check_timeout(&state, &verification);
        if (changed) {
            inputs = (MotionInputs){0};
            motion_step(&motion,&state,&inputs,now_ms());
            motion_port_apply(&motion.output);
            report_timeout(&verification);
        }
        /* Bound work to the radio's 3-deep RX FIFO so timeout is always checked. */
        for (unsigned i = 0; i < 3; ++i) {
            uint8_t bytes[32], length;
            err = nrf_receiver_read(bytes, &length);
            if (err == ESP_ERR_INVALID_SIZE) { err = ESP_OK; break; }
            if (err != ESP_OK || length == 0) break;
            CraneCommand command;
            if (!Crane_DecodeCommand(&command, bytes, length)) {
                ESP_LOGW(TAG, "Rejected malformed command");
                continue;
            }
            uint8_t previous_command = state.request.command;
            int16_t previous_speed = state.request.setpoint;
            int64_t accepted_stamp=esp_timer_get_time();
            if (receiver_state_accept(&state, &command, (uint32_t)(accepted_stamp/1000))) {
                verification.accepted_us=accepted_stamp;
                reset_result=0;
                if (command.command == CRANE_ITRIP_TEST) {
                    if (!state.estop && !state.timed_out) motion_port_diag_test();
                } else {
                    motion_port_diag_cancel(command.command == CRANE_STOP && !state.estop);
                }
                if (command.command == CRANE_RESET_FAULT) {
                    motion_port_brake_session(true);
                    motion_port_request_reset();
                    motion_port_read(&inputs);
                    reset_result=motion_port_reset_accepted() ? RESET_ACCEPTED : RESET_REJECTED;
                    motion_step(&motion,&state,&inputs,now_ms());
                    motion_port_apply(&motion.output);
                    t=telemetry(&state);
                    err=nrf_receiver_set_ack(&t);
                    changed=true;
                    break; /* publish result before accepting another packet */
                }
                if (command.command == CRANE_STOP || command.command == CRANE_ESTOP) {
                    MotionInputs stopped = {0};
                    motion_step(&motion, &state, &stopped, now_ms());
                    motion_port_apply(&motion.output);
                }
                changed = true;
                if (previous_command != state.request.command || previous_speed != state.request.setpoint)
                    report_request(&state);
            }
        }
        if (check_timeout(&state, &verification)) {
            ESP_LOGW(TAG, "RADIO_TIMEOUT_STOP: send STOP before requesting movement again");
            report_request(&state);
            changed = true;
        }
        if (err != ESP_OK) break;
        if (check_timeout(&state, &verification)) changed = true;
        motion_port_brake_session(state.have_sequence && !state.timed_out && !state.estop && state.request.command==CRANE_STOP);
        motion_port_read(&inputs);
        if (check_timeout(&state, &verification)) changed = true;
        motion_step(&motion, &state, &inputs, now_ms());
        motion_port_apply(&motion.output);
        report_timeout(&verification);
        if (changed || (uint32_t)(now_ms() - last_ack_update) >= 100u) {
            t = telemetry(&state);
            err = nrf_receiver_set_ack(&t);
            last_ack_update = now_ms();
        }
        vTaskDelay(pdMS_TO_TICKS(5) > 0 ? pdMS_TO_TICKS(5) : 1);
    }
    receiver_state_fault(&state);
    inputs = (MotionInputs){0};
    motion_step(&motion, &state, &inputs, now_ms());
    motion_port_apply(&motion.output);
    report_request(&state);
    nrf_receiver_disable();
    status_led_update(DRIVE_TRIP);
    ESP_LOGE(TAG, "Radio SPI/I2C fault: %s. Receiver disabled; reset after checking wiring.", esp_err_to_name(err));
    vTaskDelete(NULL);
}
esp_err_t crane_receiver_start(spi_host_device_t host, mcp23017_handle_t *expander)
{
    esp_err_t err = nrf_receiver_init(host, expander);
    if (err != ESP_OK) return err;
    if (xTaskCreate(receiver_task, "crane_rx", 4096, NULL, 5, NULL) != pdPASS) {
        nrf_receiver_disable();
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "nRF24 receiver ready: channel=76, rate=1Mbps, CE=PA5, CSN=17");
    return ESP_OK;
}
