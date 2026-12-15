#include <math.h>
#include "pid.h"
#include "control_params.h"
#include "linmot.h"

#define U_MAX          LINMOT_MAX_SPEED_MM_S
#define PID_SOFT_MM    10.0f                // half gain for the first 10 mm past the deadband (still target)
#define PID_FAST_MM    20.0f                // double gain past 20 mm: a fast target is caught up
#define PID_SLEW_ACC   1000.0f              // [mm/s^2] ...
#define PID_SLEW_SPEED 60.0f                // ... for corrections below this [mm/s]

static float nonnegative(float x) { return (x > 0.0f) ? x : 0.0f; }   // NaN -> 0

void Pid_Reset(Pid *p)
{
    p->reset = true;
}

// Integral: trapezoid, frozen while the output saturates in the error's direction.
// Derivative: on the filtered distance, so a setpoint step gives no kick.
float Pid_Step(Pid *p, float y, float r, const PidGains *g, float ff, const PidShape *s)
{
    float kp = nonnegative(g->kp), ti = nonnegative(g->ti), td = nonnegative(g->td), tf = nonnegative(g->tf);
    const float ts = CTRL_TS_S;

    if (p->reset) {
        p->ui1 = 0.0f;
        p->yf1 = y;
        p->e1 = Deadband(y - s->offset - r, s->dead);
        p->reset = false;
        p->rest = false;
    }
    float a = tf / (tf + ts);
    float yf = a * p->yf1 + (1.0f - a) * y;
    float raw = (s->lowpass ? yf : y) - s->offset - r;
    // Hysteresis for a still target: the reading flips between two sensor steps (2 dead apart), so a
    // correction starts only past 2 dead and runs until the error is back inside dead.
    if (!s->still) p->rest = false;
    else if (fabsf(raw) <= s->dead) p->rest = true;
    else if (fabsf(raw) > 2.0f * s->dead) p->rest = false;
    float e = p->rest ? 0.0f : Deadband(raw, s->dead);

    float up = kp * e;
    if (s->still)
        up = (fabsf(e) <= PID_SOFT_MM) ? 0.5f * kp * e : kp * (e - copysignf(0.5f * PID_SOFT_MM, e));
    if (fabsf(e) > PID_FAST_MM)
        up += kp * (e - copysignf(PID_FAST_MM, e));
    float ud = (td > 0.0f) ? kp * td / ts * (yf - p->yf1) : 0.0f;
    float ui = 0.0f;
    if (ti > 0.0f) {
        ui = p->ui1 + kp * ts / ti * (e + p->e1) / 2.0f;
        float u = up + ui + ud + ff;
        if ((u > U_MAX && e > 0.0f) || (u < -U_MAX && e < 0.0f)) ui = p->ui1;
        ui = Limit(ui, U_MAX);
    }
    p->ui1 = ui;
    p->e1 = e;
    p->yf1 = yf;
    return Limit(up + ui + ud + ff, U_MAX);
}

// A sensor step or a small target move gives a gentle move; a large one starts at the LinMot's ramp.
float Slew_Step(Slew *s, float c)
{
    const float step = PID_SLEW_ACC * CTRL_TS_S;
    if (fabsf(c) >= PID_SLEW_SPEED) s->last = c;
    else s->last = (c > s->last + step) ? s->last + step : (c < s->last - step) ? s->last - step : c;
    return s->last;
}
