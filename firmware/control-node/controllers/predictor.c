#include <math.h>
#include "predictor.h"
#include "control_params.h"

#define PRED_VDEAD         8.0f             // target speeds below this are ignored [mm/s]
#define PRED_VCAP          30.0f            // followed blindly up to this [mm/s]: a stop is seen ~0.1 s late,
                                            // in which 30 mm/s moves 3 mm, the sensor noise
#define PRED_MAX_TRAVEL_MM 8.0f             // more in one sample: a new zero was taken

float Predictor_Step(Predictor *p, float y, float pos, bool init, float sigmaA, float *ff)
{
    float travel = pos - p->lastPos;
    p->lastPos = pos;
    if (init || fabsf(travel) > PRED_MAX_TRAVEL_MM) {
        Kalman2_Reset(&p->kf);
        travel = 0.0f;
    }
    float d = Kalman2_Update(&p->kf, y, PLANT_K * travel, sigmaA);

    float v = p->kf.started ? Limit(p->kf.v, PRED_VCAP) : 0.0f;
    *ff = Deadband(v, fmaxf(PRED_VDEAD, SensorStepMm(d))) / PLANT_K;   // positive: the target moves away
    return d + v * PLANT_TAU_S;
}
