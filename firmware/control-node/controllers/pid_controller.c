#include <math.h>
#include <stdbool.h>
#include "pid_controller.h"
#include "app_handlers.h"
#include "linmot.h"
#include "messages.h"

#define U_MAX LINMOT_MAX_SPEED_MM_S

static bool reset = true;                   // next computation starts without jump or derivative kick
static uint16_t lastCount;                  // distance counter at the last computation
static float ui1, e1, yf1;                  // integral, error and filtered distance of the last sample

static float nonnegative(float x)          { return (x > 0.0f) ? x : 0.0f; }   // NaN -> 0
static float limit(float x, float m)       { return (x > m) ? m : (x < -m) ? -m : x; }

// e = y - r: a distance above the setpoint gives a positive speed, which moves the sensor towards
// the target. Ti = 0: no integral; Td = 0: no derivative.
//   integral: trapezoid; not updated while the output is saturated and the error pushes further
//     (conditional integration: a clamp alone winds up during large steps)
//   derivative: on the distance through a first-order filter Tf, so a setpoint step gives no kick
static float pid(float y, float r, const PidGains *g)
{
    float kp = nonnegative(g->kp), ti = nonnegative(g->ti), td = nonnegative(g->td);
    float tf = nonnegative(g->tf);
    const float ts = PID_TS_S;

    if (reset) {
        ui1 = 0.0f; yf1 = y; e1 = y - r;
        reset = false;
    }
    float e  = y - r;
    float up = kp * e;
    float a  = tf / (tf + ts);
    float yf = a * yf1 + (1.0f - a) * y;
    float ud = (td > 0.0f) ? kp * td / ts * (yf - yf1) : 0.0f;   // + because e = y - r
    float ui = 0.0f;
    if (ti > 0.0f) {
        ui = ui1 + kp * ts / ti * (e + e1) / 2.0f;
        float u = up + ui + ud;
        if ((u > U_MAX && e > 0.0f) || (u < -U_MAX && e < 0.0f)) ui = ui1;
        ui = limit(ui, U_MAX);
    }
    ui1 = ui; e1 = e; yf1 = yf;
    return limit(up + ui + ud, U_MAX);
}

Result HandlePidController(void)
{
    bool running, timeout;
    App_IsRunning(&running);
    App_IsDistanceTimeout(&timeout);        // stale distance: stop until new data
    if (!running || timeout) {
        reset = true;
        return App_SetSpeedCommand(0.0f);
    }
    uint16_t count;
    App_DistanceCount(&count);
    if (count == lastCount && !reset) return RESULT(RES_NO_DATA);   // no new distance since the last run
    lastCount = count;

    int16_t y, r;
    App_DistanceMm(&y);
    App_SetpointMm(&r);
    PidGains g;
    Read_PidGains(&g);
    return App_SetSpeedCommand(pid((float)y, (float)r, &g));
}
