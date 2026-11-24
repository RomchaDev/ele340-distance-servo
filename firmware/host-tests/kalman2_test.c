// Host test of the two-state Kalman filter (kalman2_filter.c). Not part of the STM32 project.
// 1. Checks one step against the hand calculation.
// 2. Simulates a target moved by hand and compares the two-state filter with a filter that only
//    knows the distance (one state, written out below only for this comparison).
//
// Build and run (from this folder):
//   cc -std=c11 -Wall -Wextra -I../control-node/controllers kalman2_test.c
//      ../control-node/controllers/kalman2_filter.c -lm
//   ./a.out
//   ./a.out --csv   prints the time series instead (for plots)

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "kalman2_filter.h"

static int failures;

static void check(int ok, const char *what)
{
    printf("%s %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok) failures++;
}

static float gauss(void)   // random number, normal distribution, standard deviation 1
{
    double u1 = (rand() + 1.0) / (RAND_MAX + 2.0), u2 = (rand() + 1.0) / (RAND_MAX + 2.0);
    return (float)(sqrt(-2.0 * log(u1)) * cos(6.283185307179586 * u2));
}

// ---------------------------------------------------------------- 1. one step by hand

// Same numbers as in my notebook: start at 400 mm, speed 0, P = [1 0; 0 40000],
// LinMot stands, the sensor shows 401 mm. Expected: Kd = 0.833, Kv = 66.7, d = 400.83, v = 66.7.
static void test_one_step(void)
{
    Kalman2Filter kf;
    Kalman2_Reset(&kf);
    Kalman2_Update(&kf, 400.0f, 0.0f, 1000.0f);
    check(kf.d == 400.0f && kf.v == 0.0f, "start: d = first measurement, v = 0");

    Kalman2_Update(&kf, 401.0f, 0.0f, 1000.0f);
    check(fabsf(kf.Kd - 0.833f) < 0.001f, "Kd = 0.833");
    check(fabsf(kf.Kv - 66.7f) < 0.1f, "Kv = 66.7");
    check(fabsf(kf.d - 400.83f) < 0.01f, "d = 400.83");
    check(fabsf(kf.v - 66.7f) < 0.1f, "v = 66.7");
    check(fabsf(kf.p22 - 13378.0f) < 5.0f, "p22 = 13378 (we learned something about the speed)");
}

// The target moves away at a constant speed: the two-state filter should find the speed.
static void test_constant_speed(void)
{
    Kalman2Filter kf;
    Kalman2_Reset(&kf);
    for (int k = 0; k < 300; k++) Kalman2_Update(&kf, 500.0f + 1.0f * (float)k, 0.0f, 1000.0f); // 1 mm per sample = 100 mm/s
    check(fabsf(kf.v - 100.0f) < 2.0f, "finds a constant target speed of 100 mm/s");
    check(fabsf(kf.d - 799.0f) < 0.5f, "no lag at constant speed");
}

// Our own travel only (target stands): the speed must stay about 0.
static void test_own_travel(void)
{
    Kalman2Filter kf;
    Kalman2_Reset(&kf);
    float trueD[600];
    for (int k = 0; k < 600; k++) {
        trueD[k] = 800.0f - 0.5f * (float)k;                              // we move 0.5 mm per sample towards it
        int seen = k - (int)KALMAN2_DELAY_SAMPLES;                          // the sensor is late
        float z = trueD[seen < 0 ? 0 : seen];
        Kalman2_Update(&kf, z, k == 0 ? 0.0f : 0.5f, 1000.0f);
    }
    check(fabsf(kf.v) < 2.0f, "own travel is not mistaken for target speed");
    check(fabsf(kf.d - trueD[599 - KALMAN2_DELAY_SAMPLES]) < 0.5f, "follows our own travel with the delay");
}

// ---------------------------------------------------------------- 2. target moved by hand

// One-state filter for comparison: the model says the target stands still (d_k = d_(k-1)),
// Q = 0.25 mm^2 per sample (50 mm/s * 10 ms, squared), same R(d) as the two-state filter.
typedef struct { float d, P; bool started; } OneState;

static float one_state_update(OneState *f, float z)
{
    const float q = 0.25f;
    if (!f->started) {
        f->d = z;
        f->P = Kalman2_SensorR(z);
        f->started = true;
        return f->d;
    }
    float pPred = f->P + q;                              // predict: d stays, uncertainty grows
    float K = pPred / (pPred + Kalman2_SensorR(f->d));   // gain
    f->d = f->d + K * (z - f->d);                        // correct
    f->P = (1.0f - K) * pPred;
    return f->d;
}

// Target position [mm] over time: stands, moves away, stands, moves back fast, stands.
static float target_mm(float t)
{
    if (t < 1.0f) return 600.0f;
    if (t < 3.0f) return 600.0f + 100.0f * (t - 1.0f);         // away at 100 mm/s
    if (t < 4.0f) return 800.0f;
    if (t < 5.0f) return 800.0f - 150.0f * (t - 4.0f);         // back at 150 mm/s
    return 650.0f;
}

static void simulate(int csv)
{
    const int N = 700;                // 7 s
    const int HOLD = 4;               // the sensor gives a new value only every 4th sample (~40 ms)
    float history[1024];
    OneState k1 = { 0 };
    Kalman2Filter k2;
    Kalman2_Reset(&k2);
    srand(1);

    double e1 = 0.0, e2 = 0.0, eRaw = 0.0, max1 = 0.0, max2 = 0.0;
    float z = 0.0f;
    if (csv) printf("t_s,true_mm,measured_mm,kalman1_mm,kalman2_mm,kalman2_speed_mm_s\n");

    for (int k = 0; k < N; k++) {
        float t = (float)k * KALMAN2_TS_S;
        history[k] = target_mm(t);                             // LinMot stands still at 0, so d = target
        int seen = k - (int)KALMAN2_DELAY_SAMPLES;
        float shownTrue = history[seen < 0 ? 0 : seen];        // what a perfect but late sensor shows
        if (k % HOLD == 0) z = shownTrue + sqrtf(Kalman2_SensorR(shownTrue)) * gauss();

        float x1 = one_state_update(&k1, z);
        float x2 = Kalman2_Update(&k2, z, 0.0f, KALMAN2_SIGMA_A_DEFAULT);

        if (csv) {
            printf("%.2f,%.2f,%.2f,%.2f,%.2f,%.1f\n", t, shownTrue, z, x1, x2, k2.v);
        } else if (k > 50) {                                   // skip the start
            double a = x1 - shownTrue, b = x2 - shownTrue, c = z - shownTrue;
            e1 += a * a; e2 += b * b; eRaw += c * c;
            if (fabs(a) > max1) max1 = fabs(a);
            if (fabs(b) > max2) max2 = fabs(b);
        }
    }
    if (csv) return;

    int n = N - 51;
    double rms1 = sqrt(e1 / n), rms2 = sqrt(e2 / n), rmsRaw = sqrt(eRaw / n);
    printf("\nTarget moved by hand (600 -> 800 at 100 mm/s, back to 650 at 150 mm/s):\n");
    printf("  error of the raw sensor        RMS %5.2f mm\n", rmsRaw);
    printf("  error of the one-state filter  RMS %5.2f mm, max %5.2f mm\n", rms1, max1);
    printf("  error of the two-state filter  RMS %5.2f mm, max %5.2f mm\n", rms2, max2);
    check(rms2 < rms1, "two-state filter is better than the one-state filter for a moving target");
}

int main(int argc, char **argv)
{
    if (argc > 1 && strcmp(argv[1], "--csv") == 0) {
        simulate(1);
        return 0;
    }
    test_one_step();
    test_constant_speed();
    test_own_travel();
    simulate(0);
    printf("\n%s\n", failures ? "SOME CHECKS FAILED" : "all checks passed");
    return failures ? 1 : 0;
}
