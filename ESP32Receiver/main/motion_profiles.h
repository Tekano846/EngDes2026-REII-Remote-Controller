#pragma once
#include "motion_port.h"
#define PROFILE_DECL(p) \
 esp_err_t p##_park(void); \
 esp_err_t p##_init(mcp23017_handle_t *); \
 void p##_read(MotionInputs *); \
 void p##_apply(const MotionOutput *); \
 void p##_telemetry(CraneTelemetry *); \
 void p##_brake_session(bool); \
 void p##_request_reset(void); \
 bool p##_reset_accepted(void);
PROFILE_DECL(bench)
void bench_diag_test(void);
void bench_diag_cancel(void);
