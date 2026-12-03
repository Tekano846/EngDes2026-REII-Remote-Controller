#include "motion_control.h"
#include <assert.h>
#include <stdio.h>

static ReceiverState rx;
static MotionControl motor;
static MotionInputs inputs = {.hoist_ready=true};
static uint32_t now;
static void send(uint8_t command, int16_t speed)
{
    CraneCommand packet = {rx.request.sequence+1,command,speed};
    uint8_t frame[CRANE_CMD_SIZE];
    Crane_EncodeCommand(frame,&packet);
    assert(Crane_DecodeCommand(&packet,frame,sizeof(frame)));
    assert(receiver_state_accept(&rx,&packet,++now));
    motion_step(&motor,&rx,&inputs,now);
}
int main(void)
{
    receiver_state_init(&rx);
    motion_init(&motor,0);
    send(CRANE_UP,750);
    assert(motor.output.hoist_enable && motor.output.hoist_speed==750);
    assert(!motor.output.brake_release && !motor.output.lateral_enable);
    send(CRANE_DOWN,200);
    assert(!motor.output.hoist_enable && motor.output.reason==MOTION_REVERSING);
    send(CRANE_STOP,0);
    send(CRANE_DOWN,200);
    assert(motor.output.hoist_enable && motor.output.direction==CRANE_DOWN);
    inputs.lower_limit=true;
    send(CRANE_DOWN,300);
    assert(!motor.output.hoist_enable && motor.output.reason==MOTION_LIMIT);
    inputs.lower_limit=false;
    send(CRANE_DOWN,300);
    assert(!motor.output.hoist_enable);
    send(CRANE_STOP,0);
    inputs.upper_limit=true;
    send(CRANE_DOWN,300);
    assert(motor.output.hoist_enable);
    inputs.drive_fault=true;
    send(CRANE_DOWN,300);
    assert(!motor.output.hoist_enable);
    inputs.drive_fault=false;
    send(CRANE_DOWN,300);
    assert(!motor.output.hoist_enable);
    send(CRANE_STOP,0);
    inputs.hoist_ready=false;
    send(CRANE_DOWN,300);
    assert(!motor.output.hoist_enable);
    inputs.hoist_ready=true;
    send(CRANE_DOWN,300);
    assert(!motor.output.hoist_enable);
    send(CRANE_STOP,0);
    send(CRANE_DOWN,300);
    assert(motor.output.hoist_enable);
    now += RECEIVER_TIMEOUT_MS;
    assert(receiver_state_tick(&rx,now));
    motion_step(&motor,&rx,&inputs,now);
    assert(!motor.output.hoist_enable);
    send(CRANE_STOP,0);
    inputs.upper_limit=false;
    send(CRANE_UP,300);
    assert(motor.output.hoist_enable);
    send(CRANE_ESTOP,0);
    send(CRANE_STOP,0);
    send(CRANE_UP,300);
    assert(!motor.output.hoist_enable && motor.output.reason==MOTION_ESTOP);
    CraneCommand reset = {rx.request.sequence+1,CRANE_RESET_FAULT,0};
    assert(!receiver_state_accept(&rx,&reset,++now)); /* E-stop cannot be reset */
    receiver_state_init(&rx);
    assert(!receiver_state_accept(&rx,&reset,++now)); /* needs prior STOP */
    send(CRANE_STOP,0);
    send(CRANE_RESET_FAULT,0);
    assert(rx.request.command==CRANE_STOP && !motor.output.hoist_enable);
    reset.sequence=rx.request.sequence;
    assert(!receiver_state_accept(&rx,&reset,++now)); /* duplicate */
    send(CRANE_UP,300);
    reset.sequence=rx.request.sequence+1;
    assert(!receiver_state_accept(&rx,&reset,++now)); /* cannot reset while moving */
    puts("PASS: radio decode, UP/DOWN, limits, reversal, rearm, fault, timeout, E-stop");
}
