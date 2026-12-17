#include <math.h>
#include "kalman2_filter.h"

// Sensor noise (1 std) over the distance: voltage std of the calibration dwells / curve slope.
static const float noiseD[]     = { 200.0f, 400.0f, 600.0f, 800.0f, 1000.0f, 1200.0f };
static const float noiseSigma[] = {   0.5f,   1.0f,   2.5f,   6.0f,   10.0f,   18.0f };
#define NOISE_POINTS (sizeof noiseD / sizeof noiseD[0])

float Kalman2_SensorR(float d)
{
    float s;
    if (!(d > noiseD[0])) {                          // closer than the table, also NaN
        s = noiseSigma[0];
    } else if (d >= noiseD[NOISE_POINTS - 1u]) {     // further than the table
        s = noiseSigma[NOISE_POINTS - 1u];
    } else {
        unsigned i = 1u;
        while (d > noiseD[i]) i++;                   // noiseD[i-1] < d <= noiseD[i]
        float t = (d - noiseD[i - 1u]) / (noiseD[i] - noiseD[i - 1u]);
        s = noiseSigma[i - 1u] + t * (noiseSigma[i] - noiseSigma[i - 1u]);
    }
    return s * s * KALMAN2_R_SCALE * KALMAN2_R_SCALE; // Measurements usually repeat => variance is actually larger
}

void Kalman2_Reset(Kalman2Filter *kf)
{
    kf->started = false;
}

static void start(Kalman2Filter *kf, float z)
{
    kf->d = z;
    kf->v = 0.0f;
    kf->p11 = Kalman2_SensorR(z);
    kf->p12 = 0.0f;
    kf->p22 = KALMAN2_SIGMA_V_START * KALMAN2_SIGMA_V_START;
    kf->Kd = 1.0f;
    kf->Kv = 0.0f;
    kf->nu = 0.0f;
    for (unsigned i = 0; i <= KALMAN2_DELAY_SAMPLES; i++) kf->travel[i] = 0.0f;
    kf->head = 0;
    kf->started = true;
}

float Kalman2_Update(Kalman2Filter *kf, float z, float travelMm, float sigmaA)
{
    const float Ts = KALMAN2_TS_S;

    if (!(sigmaA > 0.0f)) sigmaA = KALMAN2_SIGMA_A_DEFAULT;    // also catches NaN from the PC

    if (!kf->started) {
        start(kf, z);
        return kf->d;
    }

    // The travel from KALMAN2_DELAY_SAMPLES ago is what the sensor shows now.
    kf->travel[kf->head] = travelMm;
    kf->head = (uint8_t)((kf->head + 1u) % (KALMAN2_DELAY_SAMPLES + 1u));
    float shown = kf->travel[kf->head];

    // Innovations staying on one side: the hand starts or stops; a larger sigmaA lets the speed follow.
    if (fabsf(kf->nu) > KALMAN2_MANEUVER_NU) sigmaA *= KALMAN2_MANEUVER_GAIN;
    float s2 = sigmaA * sigmaA;
    float q11 = s2 * Ts * Ts * Ts * Ts / 4.0f;
    float q12 = s2 * Ts * Ts * Ts / 2.0f;
    float q22 = s2 * Ts * Ts;

    // ---- 1. Predict the state: x_pred = A*x + B*u
    // The gap changes by the target's motion (Ts*v) and by our own travel. Only the travel the sensor can
    // already show (from 70 ms ago) is subtracted: what is left of a change in the reading is the target.
    // This is what lets the filter tell its own motion from the target's and estimate the target's speed.
    float dPred = kf->d + Ts * kf->v - shown;
    float vPred = kf->v;

    // ---- 2. Predict the uncertainty: P_pred = A*P*A^T + Q  (written out for A = [1 Ts; 0 1])
    float p11 = kf->p11 + 2.0f * Ts * kf->p12 + Ts * Ts * kf->p22 + q11;
    float p12 = kf->p12 + Ts * kf->p22 + q12;
    float p22 = kf->p22 + q22;

    // ---- 3. Kalman gain: K = P_pred H^T / (p11 + R), H = [1 0]
    float r = Kalman2_SensorR(dPred);
    float s = p11 + r;
    kf->Kd = p11 / s;
    kf->Kv = p12 / s;

    // ---- 4. Correct with the measurement: x = x_pred + K*(z - H*x_pred)
    float e = z - dPred;                    // innovation: how far the reading is from the prediction
    float sd = sqrtf(s);
    // A reading more than 3 standard deviations off is clipped: a glitch moves the estimate only a little.
    if (e > KALMAN2_GATE * sd) e = KALMAN2_GATE * sd;
    if (e < -KALMAN2_GATE * sd) e = -KALMAN2_GATE * sd;
    kf->nu += KALMAN2_NU_ALPHA * (e / sd - kf->nu);
    kf->d = dPred + kf->Kd * e;
    kf->v = vPred + kf->Kv * e;

    // ---- 5. New uncertainty: P = (I - K*H)*P_pred
    kf->p11 = (1.0f - kf->Kd) * p11;
    kf->p12 = (1.0f - kf->Kd) * p12;
    kf->p22 = p22 - kf->Kv * p12;

    // NaN or an absurd speed: restart with the next sample.
    if (!(kf->d == kf->d) || !(kf->v == kf->v) || kf->v > KALMAN2_MAX_SPEED || kf->v < -KALMAN2_MAX_SPEED) {
        kf->started = false;
        return z;
    }
    return kf->d;
}
