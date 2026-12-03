#include "receiver_state.h"
#include <string.h>
static bool moving(uint8_t c) { return c >= CRANE_UP && c <= CRANE_RIGHT; }
void receiver_state_init(ReceiverState *s)
{
    memset(s, 0, sizeof(*s));
    s->request.command = CRANE_STOP;
}
void receiver_state_fault(ReceiverState *s)
{
    s->request.command = s->estop ? CRANE_ESTOP : CRANE_STOP;
    s->request.setpoint = 0;
    s->timed_out = true;
}
bool receiver_state_accept(ReceiverState *s, const CraneCommand *c, uint32_t now)
{
    /* Validate even when called outside the packet decoder. */
    if (c->command > CRANE_ITRIP_TEST || c->setpoint < 0 || c->setpoint > CRANE_MAX_SPEED ||
        (!moving(c->command) && c->setpoint != 0)) return false;
    uint32_t delta = c->sequence - s->request.sequence;
    bool newer = !s->have_sequence || (delta != 0 && delta < 0x80000000u);
    /* STOP/ESTOP always stop, even across a transmitter reboot. After a
       timeout, a STOP provides a new sequence baseline before movement. */
    bool stopping = c->command == CRANE_STOP || c->command == CRANE_ESTOP;
    if (!newer && !stopping) return false;
    if (s->timed_out && !stopping) return false;
    if ((c->command == CRANE_RESET_FAULT || c->command == CRANE_ITRIP_TEST) && (!s->have_sequence || s->estop || s->request.command != CRANE_STOP)) return false;
    if (c->command == CRANE_ESTOP) s->estop = true;
    s->last_valid_ms = now;
    s->have_sequence = true;
    s->timed_out = false;
    s->request = *c;
    if (s->estop) {
        s->request.command = CRANE_ESTOP;
        s->request.setpoint = 0;
    } else if (c->command == CRANE_HEARTBEAT || c->setpoint == 0) {
        s->request.command = CRANE_STOP;
        s->request.setpoint = 0;
    }
    return true;
}
bool receiver_state_tick(ReceiverState *s, uint32_t now)
{
    if (s->have_sequence && !s->timed_out &&
        (uint32_t)(now - s->last_valid_ms) >= RECEIVER_TIMEOUT_MS) {
        receiver_state_fault(s);
        return true;
    }
    return false;
}
uint8_t receiver_state_status(const ReceiverState *s)
{
    return s->estop ? 2 : moving(s->request.command) && s->request.setpoint > 0 ? 1 : 0;
}
