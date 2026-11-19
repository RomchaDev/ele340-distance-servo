#include "pid_core.h"

void Pid_Reset(PidState *s)
{
    s->reset = true;
}

static float non_negative(float v)
{
    return (v > 0.0f) ? v : 0.0f;           // also NaN -> 0
}

void Pid_Sanitise(PidParams *p)
{
    p->kp = non_negative(p->kp);
    p->ti = non_negative(p->ti);
    p->td = non_negative(p->td);
    p->tf = non_negative(p->tf);
    if (!(p->b >= 0.0f && p->b <= 1.0f)) p->b = (p->b < 0.0f) ? 0.0f : 1.0f;   // NaN -> 1
    p->uMax = non_negative(p->uMax);
}

static float clamp(float v, float lim)
{
    return (v > lim) ? lim : (v < -lim) ? -lim : v;
}

// A distance above the setpoint gives a positive speed (towards the target).
float Pid_Compute(PidState *s, const PidParams *p, float y, float r)
{
    if (s->reset || !(s->ui_1 == s->ui_1)) {   // first sample after a start (or a NaN got in)
        s->ui_1 = 0.0f;
        s->rx_1 = r;
        s->ymf_1 = y;
        s->e_1 = y - r;
        s->reset = false;
    }

    // Setpoint prefilter (b*Ti*s + 1)/(Ti*s + 1): b = 1 passes r unchanged, smaller b softens setpoint steps.
    float c   = (p->ti > 0.0f) ? p->ti / (p->ti + PID_TS_S) : 0.0f;
    float rx  = c * s->rx_1 + (1.0f - c) * r;
    float rf  = p->b * r + (1.0f - p->b) * rx;
    float e   = y - rf;

    float up  = p->kp * e;

    // D on the filtered measurement (no kick on setpoint steps); + because e = y - r.
    float a   = p->tf / (p->tf + PID_TS_S);
    float ymf = a * s->ymf_1 + (1.0f - a) * y;
    float ud  = (p->td > 0.0f) ? p->kp * p->td / PID_TS_S * (ymf - s->ymf_1) : 0.0f;

    // I with the trapezoid rule; anti-windup: no integration while the output is saturated and the
    // error would push it further.
    float ui = 0.0f;
    if (p->ti > 0.0f) {
        ui = s->ui_1 + p->kp * PID_TS_S / p->ti * (e + s->e_1) / 2.0f;
        float uTry = up + ui + ud;
        bool pushingOut = (uTry > p->uMax && e > 0.0f) || (uTry < -p->uMax && e < 0.0f);
        if (pushingOut) ui = s->ui_1;
        ui = clamp(ui, p->uMax);
    }

    float u = clamp(up + ui + ud, p->uMax);
    s->ui_1 = ui;
    s->e_1 = e;
    s->ymf_1 = ymf;
    s->rx_1 = rx;
    return u;
}
