#ifndef MOTION_CONTROL_H
#define MOTION_CONTROL_H
#include <stdbool.h>
#include <stdint.h>
#include "receiver_state.h"
/* Logical inputs, NOT GPIO levels. An open NC switch must mean active.
 * valid is false until the physical inputs have been read successfully. */
typedef struct {
    bool valid;
    bool left_limit;
    bool right_limit;
    bool drive_fault;
    bool hoist_ready, upper_limit, lower_limit;
} MotionInputs;
typedef enum {
    MOTION_STOPPED, MOTION_REQUESTED, MOTION_INPUTS_UNKNOWN,
    MOTION_LIMIT, MOTION_DRIVE_FAULT, MOTION_HOIST_UNCONFIGURED,
    MOTION_ESTOP, MOTION_LINK_LOST, MOTION_REVERSING
} MotionReason;
typedef struct {
    uint8_t direction;
    uint16_t lateral_speed; /* 0..1000 requested effort, NOT measured speed */
    bool lateral_enable;
    bool hoist_enable;
    uint16_t hoist_speed;
    bool brake_release;    /* always false; does not actuate a physical brake */
    MotionReason reason;
} MotionOutput;
typedef struct {
    MotionOutput output;
    uint32_t last_ms;
    uint8_t last_direction;
    bool hoist_stop_required;
} MotionControl;
void motion_init(MotionControl *m, uint32_t now);
void motion_step(MotionControl *m, const ReceiverState *s,
                 const MotionInputs *inputs, uint32_t now);
const char *motion_reason_name(MotionReason reason);
#endif
