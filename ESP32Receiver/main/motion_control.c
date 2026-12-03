#include "motion_control.h"
#include <string.h>
static void disable(MotionControl *m, MotionReason reason)
{
    memset(&m->output, 0, sizeof(m->output));
    m->output.direction = CRANE_STOP;
    m->output.reason = reason;
}
void motion_init(MotionControl *m, uint32_t now)
{
    memset(m, 0, sizeof(*m));
    m->last_ms = now;
    m->last_direction = CRANE_STOP;
    disable(m, MOTION_STOPPED);
}
void motion_step(MotionControl *m, const ReceiverState *s,
                 const MotionInputs *in, uint32_t now)
{
    uint32_t elapsed = now - m->last_ms;
    m->last_ms = now;
    /* Do not jump to full effort after a delayed scheduler iteration. */
    if (elapsed > 20u) elapsed = 20u;
    const uint8_t command = s->request.command;
    if (s->have_sequence && !s->timed_out && command == CRANE_STOP)
        m->hoist_stop_required = false;
    if (m->output.hoist_enable && command != CRANE_STOP &&
        (command != m->output.direction || !in->hoist_ready || in->drive_fault ||
         (command == CRANE_UP && in->upper_limit) || (command == CRANE_DOWN && in->lower_limit)))
        m->hoist_stop_required = true;
    if (s->estop) { disable(m, MOTION_ESTOP); return; }
    if (s->timed_out) { disable(m, MOTION_LINK_LOST); return; }
    if (in->drive_fault) {
        if (command == CRANE_UP || command == CRANE_DOWN) m->hoist_stop_required = true;
        disable(m, MOTION_DRIVE_FAULT); return;
    }
    if (!s->have_sequence || command == CRANE_STOP ||
        command == CRANE_HEARTBEAT || s->request.setpoint <= 0) {
        disable(m, MOTION_STOPPED); return;
    }
    if (command == CRANE_UP || command == CRANE_DOWN) {
        if (!in->hoist_ready || in->drive_fault) {
            m->hoist_stop_required = true;
            disable(m, MOTION_HOIST_UNCONFIGURED); return;
        }
        if ((command == CRANE_UP && in->upper_limit) || (command == CRANE_DOWN && in->lower_limit)) {
            m->hoist_stop_required = true;
            disable(m, MOTION_LIMIT); return;
        }
        if (m->hoist_stop_required) { disable(m, MOTION_REVERSING); return; }
        disable(m, MOTION_REQUESTED);
        m->output.direction = command;
        m->output.hoist_enable = true;
        m->output.hoist_speed = s->request.setpoint;
        return;
    }
    if (m->output.hoist_enable) disable(m, MOTION_STOPPED);
    if (command != CRANE_LEFT && command != CRANE_RIGHT) {
        disable(m, MOTION_STOPPED); return;
    }
    if (!in->valid) { disable(m, MOTION_INPUTS_UNKNOWN); return; }
    if ((command == CRANE_LEFT && in->left_limit) ||
        (command == CRANE_RIGHT && in->right_limit)) {
        disable(m, MOTION_LIMIT); return;
    }
    if (m->output.lateral_enable && command != m->last_direction) {
        disable(m, MOTION_REVERSING);
        m->last_direction = command;
        return; /* one disabled control cycle; not a hardware dead-time guarantee */
    }
    m->last_direction = command;
    uint32_t target = (uint16_t)s->request.setpoint;
    if (target > CRANE_MAX_SPEED) target = CRANE_MAX_SPEED;
    uint32_t speed = m->output.lateral_speed;
    /* 1000 units/second: zero to full request in approximately one second.
       Reductions and stops apply immediately at the logic layer. */
    speed = speed > target ? target : speed + elapsed;
    if (speed > target) speed = target;
    m->output.direction = command;
    m->output.lateral_speed = (uint16_t)speed;
    m->output.lateral_enable = speed > 0;
    m->output.reason = MOTION_REQUESTED;
}
const char *motion_reason_name(MotionReason r)
{
    static const char *const names[] = {
        "STOPPED", "REQUESTED", "LIMIT_INPUTS_UNKNOWN", "LIMIT_BLOCKED",
        "DRIVE_FAULT", "HOIST_NOT_CONFIGURED", "ESTOP", "LINK_LOST", "REVERSING"
    };
    return (unsigned)r < sizeof(names)/sizeof(names[0]) ? names[r] : "UNKNOWN";
}
