// Smith part: the distance change from the own travel that the reading does not show yet, so the
// controller works on the distance now instead of the one ~70 ms ago. Needs only the own position:
// works on the Kalman estimate or on the low-passed reading.

#ifndef SMITH_H
#define SMITH_H

#include <stdbool.h>
#include <stdint.h>
#include "control_params.h"

typedef struct {
    float pos[KALMAN2_DELAY_SAMPLES + 1u];  // own position per sample, delay ring [mm]
    uint8_t head;
    float shown;                            // own position the reading shows, through its low-pass [mm]
} Smith;

// pos: own position [mm]; tc: low-pass the reading went through [s], 0 = none. Returns K x unseen travel [mm].
float Smith_Step(Smith *s, float pos, float tc, bool init);

#endif
