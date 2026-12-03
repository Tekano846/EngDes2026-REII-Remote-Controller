#ifndef MOTION_PORT_H
#define MOTION_PORT_H
#include "motion_control.h"
/* GPIO/PWM port for detached motor bench. */
void motion_port_read(MotionInputs *inputs);
void motion_port_apply(const MotionOutput *output);
#endif

#include "mcp23017.h"
esp_err_t motion_port_park(void);
esp_err_t motion_port_init(mcp23017_handle_t *expander);

void motion_port_telemetry(CraneTelemetry *t);

void motion_port_brake_session(bool permit);
void motion_port_request_reset(void);
bool motion_port_reset_accepted(void);

bool motion_port_is_diagnostic(void);
void motion_port_diag_test(void);
void motion_port_diag_cancel(bool allow_next);
