// Setpoint profile: a new desired distance is not handed to the controller as one jump. The setpoint moves
// to it along a path the platform can follow (speed up, cruise, brake), and the path's speed is fed forward,
// so the platform follows it with almost no error and the P controller only corrects what is left.
// It acts only on setpoint changes (PC application, panel); target motion never goes through it.
// Measure uses it as the "moderate target" of the step targets: up to 400 mm/s and 3000 mm/s^2.
#include <math.h>
#include "setpoint_profile.h"
#include "control_params.h"

#define PROFILE_SPEED 400.0f                // [mm/s]
#define PROFILE_ACC   3000.0f               // [mm/s^2], below the LinMot's ramp (5000), so the platform can follow

float Profile_Step(SetpointProfile *p, float r, float from, bool init, float *ff)
{
    const float ts = CTRL_TS_S;
    if (init) {                             // start from the estimated distance: no jump at Start
        p->pos = from;
        p->speed = 0.0f;
    }
    float dist = r - p->pos;
    // Highest speed from which the path can still brake to rest at r with PROFILE_ACC: v = sqrt(2 a s).
    // A 50 mm step peaks at ~390 mm/s halfway and takes ~0.26 s.
    float vmax = fminf(PROFILE_SPEED, sqrtf(2.0f * PROFILE_ACC * fabsf(dist)));
    float dv = ((dist >= 0.0f) ? vmax : -vmax) - p->speed;
    float step = PROFILE_ACC * ts;
    p->speed += (dv > step) ? step : (dv < -step) ? -step : dv;
    if (fabsf(dist) < fabsf(p->speed) * ts) p->speed = dist / ts;   // arrive exactly
    p->pos += p->speed * ts;
    *ff = -p->speed / PLANT_K;              // a smaller setpoint: move towards the target
    return p->pos;
}
