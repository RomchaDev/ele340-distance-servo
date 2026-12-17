// Smith predictor: the platform's own travel that the distance reading cannot show yet.
// The reading reflects the platform position of PLANT_TAU_S (70 ms) ago. We know where the platform is now
// from the pulse count, so the travel since then is pos(now) - pos(70 ms ago). The caller subtracts it from
// the distance estimate: approaching the setpoint, the controller sees its own arrival 70 ms earlier and
// slows down in time instead of driving past it.
#include <math.h>
#include "smith.h"

#define RING           (KALMAN2_DELAY_SAMPLES + 1u)   // now + the 7 samples before: the oldest slot is 70 ms ago
// The platform moves at most 500 mm/s x 10 ms = 5 mm between two samples. A bigger jump of the pulse-count
// position is not motion but a new zero (the count restarts there); 8 mm leaves a margin above the 5 mm.
#define MAX_STEP_MM    8.0f

float Smith_Step(Smith *s, float pos, float tc, bool init)
{
    float last = s->pos[(s->head + RING - 1u) % RING];
    // Start, stop, distance timeout, controller change or a new zero: the stored positions no longer match
    // the reading. Fill the history with the current position, so there is no unseen travel for the next
    // 70 ms instead of a fake jump.
    if (init || fabsf(pos - last) > MAX_STEP_MM) {
        for (uint8_t i = 0; i < RING; i++) s->pos[i] = pos;
        s->head = 0;
        s->shown = pos;
    }
    s->pos[s->head] = pos;
    s->head = (uint8_t)((s->head + 1u) % RING);
    float seen = s->pos[s->head];           // the position 70 ms ago: the one the reading reflects now
    s->shown += (seen - s->shown) * CTRL_TS_S / (fmaxf(tc, 0.0f) + CTRL_TS_S); // Apply low-pass filter if no Kalman is used
    return PLANT_K * (pos - s->shown);      // unseen own travel [mm]; positive when approaching the target
}
