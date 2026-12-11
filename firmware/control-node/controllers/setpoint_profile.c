#include <math.h>
#include "setpoint_profile.h"
#include "control_params.h"

#define PROFILE_SPEED 400.0f                // [mm/s]
#define PROFILE_ACC   3000.0f               // [mm/s^2], below the LinMot's ramp

float Profile_Step(SetpointProfile *p, float r, float from, bool init, float *ff)
{
    const float ts = CTRL_TS_S;
    if (init) {
        p->pos = from;
        p->speed = 0.0f;
    }
    float dist = r - p->pos;
    float vmax = fminf(PROFILE_SPEED, sqrtf(2.0f * PROFILE_ACC * fabsf(dist)));
    float dv = ((dist >= 0.0f) ? vmax : -vmax) - p->speed;
    float step = PROFILE_ACC * ts;
    p->speed += (dv > step) ? step : (dv < -step) ? -step : dv;
    if (fabsf(dist) < fabsf(p->speed) * ts) p->speed = dist / ts;   // arrive exactly
    p->pos += p->speed * ts;
    *ff = -p->speed / PLANT_K;              // a smaller setpoint: move towards the target
    return p->pos;
}
