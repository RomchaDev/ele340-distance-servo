// Host test of the controller arithmetic (pid_core.c, kalman2_filter.c): unit checks and a closed-loop
// simulation of the servo with and without the Kalman filter. Not part of the STM32 projects.
//
// Build and run (from this folder):
//   cc -std=c11 -Wall -Wextra -I../control-node/controllers controllers_test.c
//      ../control-node/controllers/pid_core.c ../control-node/controllers/kalman2_filter.c -lm && ./a.out
//   ./a.out --csv prints the time series of the closed-loop simulation instead (report figure).

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pid_core.h"
#include "kalman2_filter.h"

static int failures;

static void check(int ok, const char *what)
{
    printf("%s %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok) failures++;
}

static float gauss(void) // standard normal, Box-Muller
{
    double u1 = (rand() + 1.0) / (RAND_MAX + 2.0), u2 = (rand() + 1.0) / (RAND_MAX + 2.0);
    return (float)(sqrt(-2.0 * log(u1)) * cos(6.283185307179586 * u2));
}

// ---------------------------------------------------------------- unit checks

static void test_kalman_delay(void)
{
    Kalman2Filter kf;
    Kalman2_Reset(&kf);
    Kalman2_Update(&kf, 500.0f, 0.0f, 0.0f); // start at 500
    // Move 1 mm towards the target in one sample, then stand. The sensor still says 500, so the
    // prediction may show the move only KALMAN2_DELAY_SAMPLES samples later.
    float x = Kalman2_Update(&kf, 500.0f, 1.0f, 0.0f);
    for (unsigned i = 1; i < KALMAN2_DELAY_SAMPLES; i++) x = Kalman2_Update(&kf, 500.0f, 0.0f, 0.0f);
    check(KALMAN2_DELAY_SAMPLES == 0 || fabsf(x - 500.0f) < 1e-3f, "travel not used before the delay");
    float before = x;
    x = Kalman2_Update(&kf, 499.0f, 0.0f, 0.0f); // now the sensor shows it as well
    check(x < before - 0.1f, "travel used after the delay");
    check(fabsf(kf.v) < 1e-3f, "own travel is not taken as target speed");
}

static void test_kalman_gain(void)
{
    Kalman2Filter kf;
    Kalman2_Reset(&kf);
    float x = Kalman2_Update(&kf, 300.0f, 0.0f, 0.0f);
    check(x == 300.0f && kf.Kd == 1.0f, "first sample taken as it is");
    for (int i = 0; i < 200; i++) Kalman2_Update(&kf, 300.0f, 0.0f, 0.0f);
    float kNear = kf.Kd;
    Kalman2_Reset(&kf);
    for (int i = 0; i < 200; i++) Kalman2_Update(&kf, 1100.0f, 0.0f, 0.0f);
    check(kf.Kd < kNear, "trusts the sensor less far away (larger R)");
    check(Kalman2_SensorR(NAN) > 0.0f, "R defined for NaN");
}

static void test_pid(void)
{
    PidParams p = { .kp = 8.0f, .ti = 0.5f, .td = 0.0f, .tf = 0.05f, .b = 1.0f, .uMax = 200.0f };
    PidState s = { .reset = true };
    float u = Pid_Compute(&s, &p, 700.0f, 650.0f); // 50 mm too far
    check(u > 0.0f, "too far gives a positive speed (towards the target)");

    // Anti-windup: hold a large error while saturated, then reach the setpoint.
    Pid_Reset(&s);
    for (int i = 0; i < 300; i++) Pid_Compute(&s, &p, 900.0f, 650.0f);
    check(fabsf(s.ui_1) <= 200.0f, "integral bounded while saturated");
    check(s.ui_1 < 50.0f, "conditional integration keeps the integral small while saturated");

    // Derivative: a setpoint step gives no derivative kick (D acts on the measurement).
    PidParams pd = p;
    pd.td = 0.1f;
    Pid_Reset(&s);
    Pid_Compute(&s, &pd, 700.0f, 700.0f);
    float uStep = Pid_Compute(&s, &pd, 700.0f, 650.0f);
    check(fabsf(uStep - 8.0f * 50.0f) < 1.0f || uStep == 200.0f, "no derivative kick on a setpoint step");

    PidParams bad = { .kp = NAN, .ti = -1.0f, .td = NAN, .tf = -2.0f, .b = NAN, .uMax = 200.0f };
    Pid_Sanitise(&bad);
    check(bad.kp == 0.0f && bad.ti == 0.0f && bad.td == 0.0f && bad.tf == 0.0f && bad.b == 1.0f,
          "sanitise: NaN and negative values");
}

// ---------------------------------------------------------------- closed-loop simulation

// Plant: dy/dt = -u (target still) or -(u - vTarget), measurement delayed by KALMAN2_DELAY_SAMPLES
// samples, noise R(d) of the Sharp sensor. Speed limited to 200 mm/s, acceleration to 2000 mm/s^2.
typedef struct { double posErrRms, speedRms, measErrRms, overshoot; } SimResult;

static FILE *csv; // --csv: time series of the still-target runs

static SimResult simulate(int useKalman, float sigmaA, float targetSpeed, unsigned seed)
{
    srand(seed);
    PidParams p = { .kp = 8.33f, .ti = 0.48f, .td = 0.0f, .tf = 0.05f, .b = 1.0f, .uMax = 200.0f }; // plan 5.5 example
    PidState s = { .reset = true };
    Kalman2Filter kf;
    Kalman2_Reset(&kf);

    const float ts = PID_TS_S;
    float y = 900.0f, r = 900.0f, speed = 0.0f;
    float hist[64] = { 0 }; // true distance history for the measurement delay
    for (int i = 0; i < 64; i++) hist[i] = y;
    double se = 0, su = 0, sm = 0, minY = 1e9;
    int n = 0;
    float travelLast = 0.0f;

    for (int k = 0; k < 1500; k++) { // 15 s
        if (k == 300) r = 700.0f; // setpoint step at 3 s (200 mm closer)
        for (int i = 63; i > 0; i--) hist[i] = hist[i - 1];
        hist[0] = y;
        float meas = hist[KALMAN2_DELAY_SAMPLES] + sqrtf(Kalman2_SensorR(hist[KALMAN2_DELAY_SAMPLES])) * gauss();
        float est = Kalman2_Update(&kf, meas, travelLast, sigmaA);
        float yCtrl = useKalman ? est : meas;
        float u = Pid_Compute(&s, &p, yCtrl, r);

        // LinMot: ramped speed, then the plant over one sample
        float step = 2000.0f * ts, d = u - speed;
        speed += (d > step) ? step : (d < -step) ? -step : d;
        travelLast = speed * ts;
        y -= travelLast;
        if (k >= 600) y += targetSpeed * ts * (float)sin(k * ts * 2.0); // target moving back and forth

        if (csv && targetSpeed == 0.0f && sigmaA == KALMAN2_SIGMA_A_DEFAULT)
            fprintf(csv, "%d,%.3f,%.2f,%.3f,%.3f,%.3f,%.2f,%.4f\n", useKalman, k * (double)ts, (double)r,
                    (double)y, (double)meas, (double)est, (double)u, (double)kf.Kd);
        if (k >= 300 && k < 600 && y < minY) minY = y;
        if (k >= 700) { // after the step has settled
            se += (y - r) * (y - r);
            su += u * u;
            sm += (yCtrl - hist[0]) * (yCtrl - hist[0]);
            n++;
        }
    }
    SimResult res = { sqrt(se / n), sqrt(su / n), sqrt(sm / n), 700.0 - minY };
    return res;
}

int main(int argc, char **argv)
{
    if (argc > 1 && strcmp(argv[1], "--csv") == 0) { // for the report figure
        csv = stdout;
        fprintf(csv, "kalman,t_s,setpoint_mm,true_mm,measured_mm,estimate_mm,speed_cmd_mm_s,gain\n");
        simulate(0, KALMAN2_SIGMA_A_DEFAULT, 0.0f, 7);
        simulate(1, KALMAN2_SIGMA_A_DEFAULT, 0.0f, 7);
        return 0;
    }
    test_kalman_delay();
    test_kalman_gain();
    test_pid();

    printf("\nClosed loop, PI from plan 5.5 (Kp 8.33, Ti 0.48), delay %u samples, step 900 -> 700 mm:\n",
           KALMAN2_DELAY_SAMPLES);
    const float targetSpeeds[] = { 0.0f, 50.0f };
    for (int t = 0; t < 2; t++) {
        SimResult off = simulate(0, KALMAN2_SIGMA_A_DEFAULT, targetSpeeds[t], 7);
        SimResult on = simulate(1, KALMAN2_SIGMA_A_DEFAULT, targetSpeeds[t], 7);
        SimResult onHi = simulate(1, 3000.0f, targetSpeeds[t], 7);
        printf("  target %s:\n", targetSpeeds[t] == 0.0f ? "still" : "moving (50 mm/s peak)");
        printf("    Kalman off:             overshoot %5.1f mm | position error RMS %5.2f mm | speed command RMS %6.1f mm/s | error of y seen by PID %5.2f mm\n",
               off.overshoot, off.posErrRms, off.speedRms, off.measErrRms);
        printf("    Kalman on (sA = %4.0f):  overshoot %5.1f mm | position error RMS %5.2f mm | speed command RMS %6.1f mm/s | error of y seen by PID %5.2f mm\n",
               (double)KALMAN2_SIGMA_A_DEFAULT, on.overshoot, on.posErrRms, on.speedRms, on.measErrRms);
        printf("    Kalman on (sA = 3000):  overshoot %5.1f mm | position error RMS %5.2f mm | speed command RMS %6.1f mm/s | error of y seen by PID %5.2f mm\n",
               onHi.overshoot, onHi.posErrRms, onHi.speedRms, onHi.measErrRms);
        if (t == 0) check(on.speedRms < off.speedRms, "Kalman: calmer speed command with a still target");
    }

    printf("\n%s (%d failed)\n", failures ? "FAILED" : "all passed", failures);
    return failures ? 1 : 0;
}
