#ifndef RECEIVER_STATE_H
#define RECEIVER_STATE_H
#include <stdbool.h>
#include "crane_protocol.h"
#define RECEIVER_TIMEOUT_MS 200u
/* status: 0 stopped (including timeout), 1 movement request, 2 ESTOP latched. */
typedef struct {
    CraneCommand request;
    uint32_t last_valid_ms;
    bool have_sequence;
    bool estop;
    bool timed_out;
} ReceiverState;
void receiver_state_init(ReceiverState *s);
bool receiver_state_accept(ReceiverState *s, const CraneCommand *c, uint32_t now);
bool receiver_state_tick(ReceiverState *s, uint32_t now);
void receiver_state_fault(ReceiverState *s);
uint8_t receiver_state_status(const ReceiverState *s);
#endif
