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

// Predictor (controller choice 1): the control node knows its own motion exactly (pulse count), so it
// takes it out of the sensor reading, smooths what is left (the target), and adds its own motion back
// without delay. The controller then sees the dead time only in the target's motion, not in its own.
#define PRED_K        1.02f                 // plant gain from the step test
#define PRED_TAU_S    0.048f                // dead time after the pulses, from the step test
#define PRED_TF_S     0.060f                // smoothing of the target position
#define PRED_TV_S     0.300f                // smoothing of the target speed
#define PRED_DEAD_MM  3.0f                  // no reaction to errors within the sensor noise (P5: |e| <= 3 mm)
#define PRED_VDEAD    8.0f                  // target speeds below this [mm/s] are noise at standstill: not followed
#define PRED_R_RATE   400.0f                // setpoint profile: a new setpoint is approached at up to this speed [mm/s]
#define PRED_R_ACC    3000.0f               // ... accelerating and braking at this rate [mm/s^2] (below the LinMot's)
#define PRED_HISTORY  8u                    // own positions of the last frames (> PRED_TAU_S / PID_TS_S + 1)
static float posHist[PRED_HISTORY];         // own position at each of the last frames [mm], newest at posNew
static uint8_t posNew;
static float targetMm, targetSpeed;         // estimated target position (sensor frame) and its speed
static uint8_t lastChoice = 0xFFu;          // the predictor starts afresh when it is switched on
static float profPos, profSpeed;            // setpoint profile: where the profiled setpoint is and how fast it moves

static float nonnegative(float x)          { return (x > 0.0f) ? x : 0.0f; }   // NaN -> 0
static float limit(float x, float m)       { return (x > m) ? m : (x < -m) ? -m : x; }

// e = y - r: a distance above the setpoint gives a positive speed, which moves the sensor towards
// the target. Ti = 0: no integral; Td = 0: no derivative.
//   integral: trapezoid; not updated while the output is saturated and the error pushes further
//     (conditional integration: a clamp alone winds up during large steps)
//   derivative: on the distance through a first-order filter Tf, so a setpoint step gives no kick
static float deadband(float x, float d)    { return (x > d) ? x - d : (x < -d) ? x + d : 0.0f; }

// dead: errors within +-dead give no reaction (continuous: outside, the error counts minus dead)
static float pid(float y, float r, const PidGains *g, float ff, float dead)
{
    float kp = nonnegative(g->kp), ti = nonnegative(g->ti), td = nonnegative(g->td);
    float tf = nonnegative(g->tf);
    const float ts = PID_TS_S;

    if (reset) {
        ui1 = 0.0f; yf1 = y; e1 = deadband(y - r, dead);
        reset = false;
    }
    float e  = deadband(y - r, dead);
    float up = kp * e;
    float a  = tf / (tf + ts);
    float yf = a * yf1 + (1.0f - a) * y;
    float ud = (td > 0.0f) ? kp * td / ts * (yf - yf1) : 0.0f;   // + because e = y - r
    float ui = 0.0f;
    if (ti > 0.0f) {
        ui = ui1 + kp * ts / ti * (e + e1) / 2.0f;
        float u = up + ui + ud + ff;
        if ((u > U_MAX && e > 0.0f) || (u < -U_MAX && e < 0.0f)) ui = ui1;
        ui = limit(ui, U_MAX);
    }
    ui1 = ui; e1 = e; yf1 = yf;
    return limit(up + ui + ud + ff, U_MAX);
}

// Own position PRED_TAU_S ago, interpolated between the stored frames (one per PID_TS_S).
static float delayed_position(void)
{
    float back = PRED_TAU_S / PID_TS_S;
    uint8_t k = (uint8_t)back;
    float frac = back - (float)k;
    float a = posHist[(posNew + PRED_HISTORY - k) % PRED_HISTORY];
    float b = posHist[(posNew + PRED_HISTORY - k - 1u) % PRED_HISTORY];
    return a + frac * (b - a);
}

// Setpoint profile: a new setpoint is not jumped to; the profiled setpoint moves towards it along a trapezoid
// (PRED_R_ACC, PRED_R_RATE) and its speed is fed forward, so a setpoint change is fast without a high Kp.
static float profile(float r, float from, bool init, float *ff)
{
    const float ts = PID_TS_S;
    if (init) { profPos = from; profSpeed = 0.0f; }
    float dist = r - profPos;
    float vmax = fminf(PRED_R_RATE, sqrtf(2.0f * PRED_R_ACC * fabsf(dist)));
    float want = (dist >= 0.0f) ? vmax : -vmax;
    float dv = want - profSpeed, step = PRED_R_ACC * ts;
    profSpeed += (dv > step) ? step : (dv < -step) ? -step : dv;
    if (fabsf(dist) < fabsf(profSpeed) * ts) profSpeed = dist / ts;   // arrive exactly
    profPos += profSpeed * ts;
    *ff = -profSpeed / PRED_K;                             // a smaller setpoint: move towards the target
    return profPos;
}

// Returns the distance the controller uses and, through *ff, the speed that follows the target.
static float predict(float y, float pos, bool init, float *ff)
{
    if (init) {
        for (uint8_t i = 0; i < PRED_HISTORY; i++) posHist[i] = pos;
        targetMm = y + PRED_K * pos;
        targetSpeed = 0.0f;
    }
    posNew = (uint8_t)((posNew + 1u) % PRED_HISTORY);
    posHist[posNew] = pos;
    const float ts = PID_TS_S;
    float raw = y + PRED_K * delayed_position();          // the target, as the sensor saw it PRED_TAU_S ago
    float old = targetMm;
    targetMm += (raw - targetMm) * ts / (PRED_TF_S + ts);
    targetSpeed += ((targetMm - old) / ts - targetSpeed) * ts / (PRED_TV_S + ts);
    *ff = deadband(targetSpeed, PRED_VDEAD) / PRED_K;      // positive: the target moves away, follow it
    return targetMm + targetSpeed * (PRED_TAU_S + PRED_TF_S) - PRED_K * pos;   // extrapolated to now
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
    uint8_t choice;
    App_ControllerChoice(&choice);
    float m = (float)y, rp = (float)r, ff = 0.0f, ffr = 0.0f, dead = 0.0f;
    if (choice == 1u) {
        float pos;
        bool init = reset || lastChoice != 1u;
        LinMot_PositionMm(&pos);
        m = predict((float)y, pos, init, &ff);             // before pid(), which clears `reset`
        rp = profile((float)r, m, init, &ffr);             // the profile starts where the distance is
        dead = PRED_DEAD_MM;
    }
    lastChoice = choice;
    return App_SetSpeedCommand(pid(m, rp, &g, ff + ffr, dead));
}
