#include <math.h>
#include "pid.h"
#include "control_params.h"
#include "linmot.h"

#define U_MAX          LINMOT_MAX_SPEED_MM_S
// Gain shaping. Still target: half gain for the first 10 mm past the deadband keeps the platform calm against
// sensor noise and steps. Any target: past 20 mm the error only grows when the target runs away, and double
// gain catches it up. In between, the nominal Kp.
#define PID_SOFT_MM    10.0f
#define PID_FAST_MM    20.0f
// Slew limit: corrections below 60 mm/s (a sensor step, a small target move) ramp at 1000 mm/s^2, so the
// platform moves gently; larger ones pass at once and only the LinMot's own ramp (5000 mm/s^2) limits them.
#define PID_SLEW_ACC   1000.0f              // [mm/s^2]
#define PID_SLEW_SPEED 60.0f                // [mm/s]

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
    float a = tf / (tf + ts); // alpha, how much of the old value to keep
    float yf = a * p->yf1 + (1.0f - a) * y;
    // offset: the Smith predictor's unseen travel on the low-passed path (the Kalman path subtracts it before).
    float raw = (s->lowpass ? yf : y) - s->offset - r;
    // Hysteresis for a still target: the reading flips between two sensor steps (2 dead apart), so a
    // correction starts only past 2 dead and runs until the error is back inside dead.
    if (!s->still) p->rest = false;
    else if (fabsf(raw) <= s->dead) p->rest = true;
    else if (fabsf(raw) > 2.0f * s->dead) p->rest = false;
    // Error beyond the deadband (half a sensor step, at least 3 mm): the reading cannot resolve a smaller
    // error, so chasing it would only move the platform back and forth between two sensor steps. The cost:
    // the platform may stop up to one deadband from the setpoint.
    float e = p->rest ? 0.0f : Deadband(raw, s->dead);

    float up = kp * e;
    // Still target: slope kp/2 up to 10 mm, then kp, shifted by the 5 mm lost in the half-gain part so the
    // command has no jump at 10 mm. Past 20 mm a second kp*(e - 20) doubles the slope.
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
