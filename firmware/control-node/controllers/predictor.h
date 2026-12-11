// Kalman predictor: the distance the controller works on and the target's speed to follow.
//   Kalman filter  distance and target speed from the reading, with the own travel as input
//   prediction     projects the target over the dead time and feeds its speed forward

#ifndef PREDICTOR_H
#define PREDICTOR_H

#include <stdbool.h>
#include "kalman2_filter.h"

typedef struct {
    Kalman2Filter kf;
    float lastPos;                          // own position at the last sample [mm]
} Predictor;

// y: reading, pos: own position [mm]. Returns the predicted distance; *ff: slider speed to follow the target.
float Predictor_Step(Predictor *p, float y, float pos, bool init, float sigmaA, float *ff);

#endif
