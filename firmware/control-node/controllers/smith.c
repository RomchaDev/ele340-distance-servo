#include <math.h>
#include "smith.h"

#define RING           (KALMAN2_DELAY_SAMPLES + 1u)
#define MAX_STEP_MM    8.0f                 // more in one sample: a new zero was taken

float Smith_Step(Smith *s, float pos, float tc, bool init)
{
    float last = s->pos[(s->head + RING - 1u) % RING];
    if (init || fabsf(pos - last) > MAX_STEP_MM) {
        for (uint8_t i = 0; i < RING; i++) s->pos[i] = pos;
        s->head = 0;
        s->shown = pos;
    }
    s->pos[s->head] = pos;
    s->head = (uint8_t)((s->head + 1u) % RING);
    float seen = s->pos[s->head];           // KALMAN2_DELAY_SAMPLES ago
    s->shown += (seen - s->shown) * CTRL_TS_S / (fmaxf(tc, 0.0f) + CTRL_TS_S);   // NaN -> no low-pass
    return PLANT_K * (pos - s->shown);
}
