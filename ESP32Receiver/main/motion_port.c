/* Hoist and manual trolley bench backend; guarded driver-enable handshake. */
#include "motion_profiles.h"
esp_err_t motion_port_park(void) { return bench_park(); }
esp_err_t motion_port_init(mcp23017_handle_t *io) { return bench_init(io); }
bool motion_port_is_diagnostic(void) { return false; }
void motion_port_read(MotionInputs *in) { bench_read(in); }
void motion_port_apply(const MotionOutput *out) { bench_apply(out); }
void motion_port_telemetry(CraneTelemetry *t) { bench_telemetry(t); }
void motion_port_brake_session(bool permit) { bench_brake_session(permit); }
void motion_port_request_reset(void) { bench_request_reset(); }
bool motion_port_reset_accepted(void) { return bench_reset_accepted(); }
void motion_port_diag_test(void) { bench_diag_test(); }
void motion_port_diag_cancel(bool allow) { (void)allow; bench_diag_cancel(); }
