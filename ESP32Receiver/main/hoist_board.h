#pragma once
/* NWU V2.0: PCB labels differ from ESP GPIO numbers. */
#define HOIST_UH 38 /* IO1 J7.8 */
#define HOIST_VH 39 /* IO2 J7.7 */
#define HOIST_WH 40 /* IO3 J7.6 */
#define HOIST_UL 41 /* IO4 J7.5 */
#define HOIST_VL 42 /* IO5 J7.4 */
#define HOIST_WL 1  /* IO6 J7.3 */
#define HOIST_FAULT 10 /* IOB J7.10 active low */
#define HOIST_ITRIP 21 /* IOD J7.12 active high */
#define LATERAL_IN1 18 /* IOA J7.9 */
#define LATERAL_IN2 4 /* IOC J7.11 */
#define CLEAR_TRIP_BIT 0
#define CLEAR_FAULT_BIT 1
#define UPPER_LIMIT_BIT 2
#define LOWER_LIMIT_BIT 3
#define BRAKE_RELAY_BIT 4
#define NRF_CE_BIT 5
#define HOIST_ENABLE_BIT 6 /* PA6, external fail-low input */
#define LATERAL_EN_BIT 7 /* PA7; active-high EN required; verify module */
#define LATERAL_FS_BIT 3 /* PB3; active-low FS required; verify module */
#define PORT_A_OUTPUT_MASK ((1u<<BRAKE_RELAY_BIT)|(1u<<NRF_CE_BIT)|(1u<<LATERAL_EN_BIT))

/* Persistent enable is available by default. The operator must verify that
 * all-six-low is a supported idle state and hardware shutdown is functional.
 * The dashboard requires explicit confirmation before requesting enable. */
#ifndef HOIST_ALLOW_ENABLED_IDLE
#define HOIST_ALLOW_ENABLED_IDLE 1
#endif

/* Startup-only readiness deadline (microseconds). 100 ms is a provisional
 * bench logic-test value, not a validated driver specification. Measure and
 * validate against the driver supplier before energising the power stage.
 * Once FAULT is HIGH, this deadline no longer controls ITRIP. */
#ifndef HOIST_DRIVER_READY_TIMEOUT_US
#define HOIST_DRIVER_READY_TIMEOUT_US 100000
#endif

/* Provisional relay-only bench timing; not validated for loaded hoisting. */
#ifndef HOIST_BRAKE_BENCH_SEQUENCE
#define HOIST_BRAKE_BENCH_SEQUENCE 1
#endif
#define HOIST_BRAKE_PREP_US 100000
#define HOIST_BRAKE_RELEASE_US 100000
#define HOIST_BRAKE_ENGAGE_US 100000

/* Manual trolley bench: confirm EN and FS electrical interface before wiring.
 * External fail-low FS bias, independent power cutoff and travel stops required. */
#ifndef CRANE_TROLLEY_BENCH
#define CRANE_TROLLEY_BENCH 1
#endif
#define TROLLEY_PWM_HZ 5000
#define TROLLEY_MAX_DUTY_PERCENT 100 /* full command range; unloaded bench only */
#define TROLLEY_RESTART_US 500000 /* minimum off interval; not proof of standstill */

#define TROLLEY_READY_TIMEOUT_US 100000 /* provisional enable-to-FS deadline */

/* Measured HX711 calibration supplied by operator; display only. */
#define LOAD_OFFSET_RAW 64145.0
#define LOAD_SCALE_FACTOR 62501.44
