// Target prediction: the Kalman filter's distance and target speed, brought to the present for the target's
// part, and the target's speed as feed-forward.
// The filter's distance d is the distance at the time of the reading (70 ms ago). The target has moved since:
// adding v x 70 ms moves its part to now. The platform's part is the Smith predictor's (subtracted by the
// caller). The same speed, fed forward, lets the platform move with the target without waiting for an error:
// a P controller alone needs a lasting error of v / Kp to move at speed v (12.5 mm at 100 mm/s, Kp 8).
#include <math.h>
#include "predictor.h"
#include "control_params.h"

#define PRED_VDEAD         8.0f             // target speeds below this are ignored [mm/s]: sensor steps, not motion
#define PRED_VCAP          30.0f            // followed blindly up to this [mm/s]: a stop is seen ~0.1 s late,
                                            // in which 30 mm/s moves 3 mm, the sensor noise
#define PRED_MAX_TRAVEL_MM 8.0f             // more in one sample: a new zero was taken

float Predictor_Step(Predictor *p, float y, float pos, bool init, float sigmaA, float *ff)
{
    float travel = pos - p->lastPos;
    p->lastPos = pos;
    // Same rule as the Smith predictor: more than 5 mm (500 mm/s x 10 ms) in one sample is a new zero, not
    // motion, so the filter restarts from the next reading instead of seeing an 8+ mm jump of the target.
    if (init || fabsf(travel) > PRED_MAX_TRAVEL_MM) {
        Kalman2_Reset(&p->kf);
        travel = 0.0f;
    }
    float d = Kalman2_Update(&p->kf, y, PLANT_K * travel, sigmaA);

    // The capped speed is used for both outputs: a stop is seen ~0.1 s late, and in that time the platform
    // can overshoot by at most 30 mm/s x 0.1 s = 3 mm.
    float v = p->kf.started ? Limit(p->kf.v, PRED_VCAP) : 0.0f;
    // Feed-forward speed [mm/s], zero for a still target: speeds below 8 mm/s, or below one sensor step per
    // second far away, come from the reading jumping between steps. Zero ff also tells the P controller
    // "target still" (half gain, hysteresis).
    *ff = Deadband(v, fmaxf(PRED_VDEAD, SensorStepMm(d))) / PLANT_K;   // positive: the target moves away
    return d + v * PLANT_TAU_S;             // + the target's travel during the 70 ms the reading is old
}
