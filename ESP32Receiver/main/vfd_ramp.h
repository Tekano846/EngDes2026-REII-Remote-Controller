#pragma once
#include <stdbool.h>
#include <stdint.h>
/* One update per carrier period. Shared by target and host tests. */
static inline unsigned vfd_ramp_tick(unsigned position, unsigned full, bool down)
{
    return down ? (position ? position-1u : 0u) : (position < full ? position+1u : full);
}
static inline unsigned vfd_ramp_index(unsigned position, unsigned full, unsigned intervals)
{
    return position * intervals / full;
}

/* 0 is STOP at protocol level; nonzero requests map to max(2,40*s/1000) Hz. */
static inline unsigned vfd_target_position(unsigned speed, unsigned full)
{
    if (speed > 1000u) speed = 1000u;
    return speed <= 50u ? 0u : (uint32_t)((uint64_t)full * (speed - 50u) / 950u);
}
static inline unsigned vfd_ramp_toward(unsigned position, unsigned target)
{
    return position < target ? position + 1u : position > target ? position - 1u : position;
}
