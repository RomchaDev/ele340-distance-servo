// Setpoint profile: a new setpoint is approached along a trapezoid with its speed fed forward,
// so a setpoint change is fast without a high Kp.

#ifndef SETPOINT_PROFILE_H
#define SETPOINT_PROFILE_H

#include <stdbool.h>

typedef struct { float pos, speed; } SetpointProfile;

// Starts at `from` on init. Returns the profiled setpoint; *ff: its speed for the slider [mm/s].
float Profile_Step(SetpointProfile *p, float r, float from, bool init, float *ff);

#endif
