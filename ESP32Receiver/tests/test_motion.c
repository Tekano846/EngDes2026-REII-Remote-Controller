#include <assert.h>
#include <stdio.h>
#include "motion_control.h"
static void request(ReceiverState *s, uint8_t command, int speed, uint32_t now)
{
    CraneCommand c = {s->request.sequence + 1, command, (int16_t)speed};
    assert(receiver_state_accept(s, &c, now));
}
int main(void)
{
    ReceiverState s;
    MotionControl m;
    MotionInputs in = {0};
    receiver_state_init(&s); motion_init(&m, 0);
    motion_step(&m, &s, &in, 0); assert(!m.output.lateral_enable);
    request(&s, CRANE_RIGHT, 1000, 0);
    motion_step(&m, &s, &in, 10);
    assert(m.output.reason == MOTION_INPUTS_UNKNOWN);
    in.valid = true;
    motion_init(&m, 10);
    for (unsigned t = 20; t <= 1010; t += 10) {
        request(&s, CRANE_RIGHT, 1000, t);
        motion_step(&m, &s, &in, t);
        assert(m.output.lateral_speed == t - 10);
        assert(!m.output.hoist_enable && !m.output.brake_release);
    }
    in.right_limit = true;
    motion_step(&m, &s, &in, 1020);
    assert(!m.output.lateral_enable && m.output.reason == MOTION_LIMIT);
    request(&s, CRANE_LEFT, 1000, 1030);
    motion_step(&m, &s, &in, 1030); assert(m.output.lateral_enable);
    in.left_limit = true;
    motion_step(&m, &s, &in, 1040); assert(!m.output.lateral_enable);
    in.left_limit = in.right_limit = false;
    motion_step(&m, &s, &in, 1050); assert(m.output.lateral_enable);
    request(&s, CRANE_RIGHT, 1000, 1060);
    motion_step(&m, &s, &in, 1060);
    assert(!m.output.lateral_enable && m.output.reason == MOTION_REVERSING);
    motion_step(&m, &s, &in, 1070); assert(m.output.lateral_speed == 10);
    request(&s, CRANE_RIGHT, 3, 1080);
    motion_step(&m, &s, &in, 1080); assert(m.output.lateral_speed == 3);
    in.drive_fault = true;
    motion_step(&m, &s, &in, 1090); assert(!m.output.lateral_enable);
    in.drive_fault = false;
    request(&s, CRANE_STOP, 0, 1100);
    motion_step(&m, &s, &in, 1100); assert(m.output.lateral_speed == 0);
    request(&s, CRANE_UP, 500, 1110);
    motion_step(&m, &s, &in, 1110);
    assert(m.output.reason == MOTION_HOIST_UNCONFIGURED && !m.output.hoist_enable);
    request(&s, CRANE_RIGHT, 500, 1120);
    motion_step(&m, &s, &in, 1120); assert(m.output.lateral_enable);
    assert(receiver_state_tick(&s, 1320));
    motion_step(&m, &s, &in, 1320);
    assert(!m.output.lateral_enable && m.output.reason == MOTION_LINK_LOST);
    CraneCommand c = {s.request.sequence + 1, CRANE_LEFT, 500};
    assert(!receiver_state_accept(&s, &c, 1330));
    request(&s, CRANE_STOP, 0, 1340);
    request(&s, CRANE_ESTOP, 0, 1350);
    request(&s, CRANE_RIGHT, 1000, 1360);
    motion_step(&m, &s, &in, 1360);
    assert(m.output.reason == MOTION_ESTOP && !m.output.lateral_enable);
    receiver_state_init(&s); motion_init(&m, UINT32_MAX - 5);
    request(&s, CRANE_RIGHT, 1000, UINT32_MAX - 5);
    motion_step(&m, &s, &in, 4); assert(m.output.lateral_speed == 10);
    motion_step(&m, &s, &in, 1004); assert(m.output.lateral_speed == 30);
    receiver_state_fault(&s);
    motion_step(&m, &s, &in, 1005); assert(!m.output.lateral_enable);
    puts("PASS: ramp, limits, reverse, fault, STOP, timeout, ESTOP, hoist inhibit, clock wrap");
}
