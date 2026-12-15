// PID with the gain shaping of the servo, and the slew limit of small corrections.
// e = y - r: a positive error moves the slider towards the target.

#ifndef PID_H
#define PID_H

#include <stdbool.h>
#include "messages.h"

typedef struct {
    float ui1, e1, yf1;                     // integral, error and filtered distance of the last sample
    bool reset;                             // the next step starts without a jump or derivative kick
    bool rest;                              // still target, error inside the deadband: wait for a full step
} Pid;

typedef struct {
    float dead;                             // errors within +-dead give no reaction [mm]
    bool still;                             // the target stands still: half gain for small errors
    bool lowpass;                           // P and I on the distance through the low-pass Tf
    float offset;                           // subtracted from that distance: the Smith part [mm]
} PidShape;

void Pid_Reset(Pid *p);
float Pid_Step(Pid *p, float y, float r, const PidGains *g, float ff, const PidShape *s);   // speed [mm/s]

typedef struct { float last; } Slew;

float Slew_Step(Slew *s, float c);

#endif
