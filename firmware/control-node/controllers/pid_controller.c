#include <math.h>
#include <stdbool.h>
#include "pid_controller.h"
#include "app_handlers.h"
#include "linmot.h"
#include "messages.h"
#include "kalman2_filter.h"

#define U_MAX LINMOT_MAX_SPEED_MM_S

static bool reset = true;                   // next computation starts without jump or derivative kick
static uint16_t lastCount;                  // distance counter at the last computation
static float ui1, e1, yf1;                  // integral, error and filtered distance of the last sample

// Kalman-based predictor (controller choice 1): the two-state Kalman filter (kalman2_filter.c, distance as
// the sensor sees it and target speed) takes the own, exactly known motion as input; its estimate is then
// projected to now (own travel the sensor does not show yet, target speed x dead time), and the target
// speed is fed forward. The controller sees the dead time only in the target's motion.
#define PRED_K        1.08f                 // plant gain at the working distance (450-550 mm, rig 2026-11-24)
#define PRED_TAU_S    (KALMAN2_DELAY_SAMPLES * PID_TS_S)   // dead time after the pulses (step test: 48 ms)
#define PRED_DEAD_MM  3.0f                  // no reaction to errors within the sensor noise (P5: |e| <= 3 mm) ...
#define PRED_VDEAD    8.0f                  // ... nor to target speeds below this [mm/s]; both grow with the sensor's step
#define PRED_VCAP     30.0f                 // the target's speed is followed blindly up to this [mm/s]: when the target
                                            // stops, we learn it ~0.1 s later (dead time + detection), and in that time
                                            // 30 mm/s moves the slider 3 mm, the noise. Faster targets: P closes the gap
#define PRED_R_RATE   400.0f                // setpoint profile: a new setpoint is approached at up to this speed [mm/s]
#define PRED_R_ACC    3000.0f               // ... accelerating and braking at this rate [mm/s^2] (below the LinMot's)
#define PRED_SOFT_MM  10.0f                 // at a still target, the first 10 mm of error beyond the deadband get half
                                            // the gain (a moving target the full gain: no extra lag), ...
#define PRED_FAST_MM  20.0f                 // ... errors beyond 20 mm double gain (a fast target is caught up),
#define PRED_C_ACC    1000.0f               // and a small correction changes speed at most this fast [mm/s^2] ...
#define PRED_C_SLOW   60.0f                 // ... below this speed [mm/s]: a sensor step or small target move gives a
                                            // gentle move, a large one starts at the LinMot's full ramp
#define PRED_MAX_TRAVEL_MM 8.0f             // more travel in one sample: a new zero was taken, start the filter again
#define PRED_STOP_THETA_S  0.103f           // controller 9: the largest dead time (a target's stop is seen this late) ...
#define PRED_STOP_EPS_MM   5.0f             // ... and the overshoot allowed after it (P2)
static Kalman2Filter kf;
static float lastPos;                       // own position at the last sample [mm]
static float corr;                          // the last correction (P + target speed) [mm/s], for its slew limit
static uint8_t lastChoice = 0xFFu;          // the predictor starts afresh when it is switched on
static float posHist[KALMAN2_DELAY_SAMPLES];        // controller 5: own position of the last dead time
static uint8_t posHead;
static float smYf, smPf;                    // controller 5: the reading and the delayed position through the low-pass
static bool brakeCap;                       // controller 9: no double gain; the braking curve caps the correction
static float profPos, profSpeed;            // setpoint profile: where the profiled setpoint is and how fast it moves

static float nonnegative(float x)          { return (x > 0.0f) ? x : 0.0f; }   // NaN -> 0
static float limit(float x, float m)       { return (x > m) ? m : (x < -m) ? -m : x; }

// e = y - r: a distance above the setpoint gives a positive speed, which moves the sensor towards
// the target. Ti = 0: no integral; Td = 0: no derivative.
//   integral: trapezoid; not updated while the output is saturated and the error pushes further
//     (conditional integration: a clamp alone winds up during large steps)
//   derivative: on the distance through a first-order filter Tf, so a setpoint step gives no kick
static float deadband(float x, float d)    { return (x > d) ? x - d : (x < -d) ? x + d : 0.0f; }

// The sensor's output holds a level until the distance has changed by about this much, then jumps
// (fixed target, rig 2026-11-24: ~7 mm at 450 mm, ~15 mm at 700 mm, ~20 mm at 850 mm). The deadbands are
// half a step and one step per second, so the slider does not chase the steps far away.
static float sensor_step_mm(float d)       { return 6.0f * (d / 450.0f) * (d / 450.0f); }

// dead: errors within +-dead give no reaction (continuous: outside, the error counts minus dead);
// shaped: double gain beyond PRED_FAST_MM and, if `still` (the target stands still), half the gain for the first
// PRED_SOFT_MM beyond the deadband (continuous); lowpass: on the reading through the low-pass Tf (the predictor's
// distance is already smoothed)
static float pid(float y, float r, const PidGains *g, float ff, float dead, bool shaped, bool still, bool lowpass)
{
    float kp = nonnegative(g->kp), ti = nonnegative(g->ti), td = nonnegative(g->td);
    float tf = nonnegative(g->tf);
    const float ts = PID_TS_S;

    if (reset) {
        ui1 = 0.0f; yf1 = y; e1 = deadband(y - r, dead);
        reset = false;
    }
    float a  = tf / (tf + ts);
    float yf = a * yf1 + (1.0f - a) * y;                    // the reading through the low-pass Tf
    float e  = deadband((lowpass ? yf : y) - r, dead);
    float up = kp * e;
    if (shaped) {
        if (still) up = (fabsf(e) <= PRED_SOFT_MM) ? 0.5f * kp * e : kp * (e - copysignf(0.5f * PRED_SOFT_MM, e));
        if (fabsf(e) > PRED_FAST_MM && !brakeCap) up += kp * (e - copysignf(PRED_FAST_MM, e));
    }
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

// Controller 9: the correction is capped at the speed from which the slider still stops within PRED_STOP_EPS_MM of
// the target if the target stops now: it runs on for the dead time, then brakes at the LinMot's ramp.
static float stopSafe(float c, float e)
{
    const float a = LINMOT_MAX_ACCEL_MM_S2, th = PRED_STOP_THETA_S;
    float v = a * (sqrtf(th * th + 2.0f * (fabsf(e) + PRED_STOP_EPS_MM) / (PRED_K * a)) - th);
    return limit(c, v);
}

// A correction below PRED_C_SLOW changes speed at most PRED_C_ACC; a large one goes through (the LinMot ramps it).
static float slew(float c)
{
    float step = PRED_C_ACC * PID_TS_S;
    if (fabsf(c) >= PRED_C_SLOW) corr = c;
    else corr = (c > corr + step) ? corr + step : (c < corr - step) ? corr - step : c;
    return corr;
}

// Returns the distance the controller uses and, through *ff, the speed that follows the target.
// The Kalman filter's distance estimate, as old as the reading (the own travel as its input).
static float estimate(float y, float pos, bool init, float sigmaA)
{
    float travel = pos - lastPos;
    lastPos = pos;
    if (init || fabsf(travel) > PRED_MAX_TRAVEL_MM) {   // new start or new zero: the history no longer fits
        Kalman2_Reset(&kf);
        travel = 0.0f;
    }
    return Kalman2_Update(&kf, y, PRED_K * travel, sigmaA);   // input: distance change of the own motion
}

static float predict(float y, float pos, bool init, float sigmaA, float *ff)
{
    float d = estimate(y, pos, init, sigmaA);
    float v = kf.started ? limit(kf.v, PRED_VCAP) : 0.0f;
    *ff = deadband(v, fmaxf(PRED_VDEAD, sensor_step_mm(d))) / PRED_K;   // positive: the target moves away, follow it
    return d + v * PRED_TAU_S - Kalman2_Unseen(&kf);       // projected to now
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
    brakeCap = (choice == 9u);
    if (choice == 0u) {                                    // plain PID on the low-passed reading
        lastChoice = choice;
        return App_SetSpeedCommand(pid((float)y, (float)r, &g, 0.0f, 0.0f, false, false, true));
    }
    if (choice == 4u || choice == 5u || choice == 7u) {    // comparison chain, stage 3: + Smith, adding back the
        float pos, m;                                      // own travel the reading does not show yet
        bool init = reset || lastChoice != choice;
        if (init) corr = 0.0f;
        lastChoice = choice;
        LinMot_PositionMm(&pos);
        if (choice != 5u) {                                // on the Kalman estimate (stage 2)
            m = estimate((float)y, pos, init, g.sigmaA) - Kalman2_Unseen(&kf);
        } else {                                           // on the low-passed reading (stage 1): the delayed
            if (init) {                                    // position through the same low-pass
                for (uint8_t i = 0; i < KALMAN2_DELAY_SAMPLES; i++) posHist[i] = pos;
                posHead = 0; smYf = (float)y; smPf = pos;
            }
            float tf = nonnegative(g.tf), a = tf / (tf + PID_TS_S);
            float delayed = posHist[posHead];              // the position one dead time ago
            posHist[posHead] = pos;
            posHead = (uint8_t)((posHead + 1u) % KALMAN2_DELAY_SAMPLES);
            smYf = a * smYf + (1.0f - a) * (float)y;
            smPf = a * smPf + (1.0f - a) * delayed;
            m = smYf - PRED_K * (pos - smPf);
        }
        float dead = fmaxf(PRED_DEAD_MM, 0.5f * sensor_step_mm((float)r));
        float ffr = 0.0f, rp = (choice == 7u) ? profile((float)r, m, init, &ffr) : (float)r;   // 7: the flagship
        return App_SetSpeedCommand(limit(slew(pid(m, rp, &g, 0.0f, dead, true, true, false)) + ffr, U_MAX));
                                                           // without the target prediction (+ setpoint profile)
    }
    if (choice == 3u) {                                    // comparison chain, stage 2: as stage 1, with the
        float pos;                                         // Kalman filter's estimate instead of the low-pass
        bool init = reset || lastChoice != 3u;             // (no Smith, no target prediction, no profile)
        if (init) corr = 0.0f;
        lastChoice = choice;
        LinMot_PositionMm(&pos);
        float d = estimate((float)y, pos, init, g.sigmaA);
        float dead = fmaxf(PRED_DEAD_MM, 0.5f * sensor_step_mm((float)r));
        return App_SetSpeedCommand(limit(slew(pid(d, (float)r, &g, 0.0f, dead, true, true, false)), U_MAX));
    }
    if (choice == 2u) {                                    // comparison chain, stage 1: the plain PID with the
        if (reset || lastChoice != 2u) corr = 0.0f;        // predictor's shaping (no speed estimate: half gain at
        lastChoice = choice;                               // every small error), no predictor, no profile
        float dead = fmaxf(PRED_DEAD_MM, 0.5f * sensor_step_mm((float)r));
        return App_SetSpeedCommand(limit(slew(pid((float)y, (float)r, &g, 0.0f, dead, true, true, true)), U_MAX));
    }
    float pos, ff, ffr = 0.0f;                             // 1: the predictor; 6 (comparison chain, stage 4):
    bool init = reset || lastChoice != choice;             // the same without the setpoint profile; 8: the same
    lastChoice = choice;                                   // without the Smith part; 9: the braking curve
    LinMot_PositionMm(&pos);
    float m = predict((float)y, pos, init, g.sigmaA, &ff);   // before pid(), which clears `reset`
    if (choice == 8u) m += Kalman2_Unseen(&kf);            // 8: the own travel not yet seen stays unseen
    float rp = (choice != 6u) ? profile((float)r, m, init, &ffr) : (float)r;   // the profile starts where the
                                                                                // distance is
    float dead = fmaxf(PRED_DEAD_MM, 0.5f * sensor_step_mm(m));
    if (init) corr = 0.0f;
    float c = pid(m, rp, &g, ff, dead, true, ff == 0.0f, false);   // correction: P and the target's speed
    if (brakeCap) c = stopSafe(c, m - rp);
                                                          // (still: no speed beyond the speed deadband)
    return App_SetSpeedCommand(limit(slew(c) + ffr, U_MAX));   // plus the setpoint profile, shaped by itself
}
