#include <math.h>
#include "kalman2_filter.h"

// Sensor noise (one standard deviation) against distance, from the standstill dwells in
// pc-app/calibrations/calibration-20261117-combined.json: voltage std divided by the local slope of
// the sensor curve. Far away the sensor curve is flat, so the same voltage noise gives more mm.
// Rough, one dwell per point; TODO: measure again with the final setup.
static const float noiseD[]     = { 200.0f, 400.0f, 600.0f, 800.0f, 1000.0f, 1200.0f };
static const float noiseSigma[] = {   0.5f,   1.0f,   2.5f,   6.0f,   10.0f,   18.0f };
#define NOISE_POINTS (sizeof noiseD / sizeof noiseD[0])

// R(d): look up sigma in the table (straight line between two points) and square it.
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
    return s * s * KALMAN2_R_SCALE * KALMAN2_R_SCALE;
}

void Kalman2_Reset(Kalman2Filter *kf)
{
    kf->started = false;
}

// Start from the first measurement: d = z, speed unknown (0, but with a big uncertainty).
static void start(Kalman2Filter *kf, float z)
{
    kf->d = z;
    kf->v = 0.0f;
    kf->p11 = Kalman2_SensorR(z);                                // d comes from the sensor -> same noise as the sensor
    kf->p12 = 0.0f;                                             // no link between the two errors yet
    kf->p22 = KALMAN2_SIGMA_V_START * KALMAN2_SIGMA_V_START;     // speed: we know nothing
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

    // Delay: put the newest travel in, take out the one from KALMAN2_DELAY_SAMPLES samples ago.
    // That old travel is the part of our own motion that the sensor shows now.
    kf->travel[kf->head] = travelMm;
    kf->head = (uint8_t)((kf->head + 1u) % (KALMAN2_DELAY_SAMPLES + 1u));
    float shown = kf->travel[kf->head];

    // Q from the hand acceleration. The model assumes the hand's speed changes slowly; when the recent
    // innovations stay on one side, the hand starts or stops, and a larger sigmaA lets the speed follow.
    if (fabsf(kf->nu) > KALMAN2_MANEUVER_NU) sigmaA *= KALMAN2_MANEUVER_GAIN;
    float s2 = sigmaA * sigmaA;
    float q11 = s2 * Ts * Ts * Ts * Ts / 4.0f;
    float q12 = s2 * Ts * Ts * Ts / 2.0f;
    float q22 = s2 * Ts * Ts;

    // ---- 1. Predict the state: x_pred = A*x + B*u
    float dPred = kf->d + Ts * kf->v - shown;   // target moved Ts*v away, we moved 'shown' closer
    float vPred = kf->v;                         // speed stays the same

    // ---- 2. Predict the uncertainty: P_pred = A*P*A^T + Q  (written out for A = [1 Ts; 0 1])
    float p11 = kf->p11 + 2.0f * Ts * kf->p12 + Ts * Ts * kf->p22 + q11;
    float p12 = kf->p12 + Ts * kf->p22 + q12;
    float p22 = kf->p22 + q22;

    // ---- 3. Kalman gain: K = P_pred*H^T / (H*P_pred*H^T + R)
    // H = [1 0], so H*P_pred*H^T is just p11 and P_pred*H^T is the left column [p11; p12].
    float r = Kalman2_SensorR(dPred);
    float s = p11 + r;
    kf->Kd = p11 / s;
    kf->Kv = p12 / s;

    // ---- 4. Correct with the measurement: x = x_pred + K*(z - H*x_pred)
    float e = z - dPred;                 // how much the sensor surprised us [mm]
    float sd = sqrtf(s);
    if (e > KALMAN2_GATE * sd) e = KALMAN2_GATE * sd;          // a glitch moves the estimate only so far
    if (e < -KALMAN2_GATE * sd) e = -KALMAN2_GATE * sd;
    kf->nu += KALMAN2_NU_ALPHA * (e / sd - kf->nu);
    kf->d = dPred + kf->Kd * e;
    kf->v = vPred + kf->Kv * e;          // the speed is corrected by the distance error (through p12)

    // ---- 5. New uncertainty: P = (I - K*H)*P_pred
    kf->p11 = (1.0f - kf->Kd) * p11;
    kf->p12 = (1.0f - kf->Kd) * p12;
    kf->p22 = p22 - kf->Kv * p12;

    // Safety: if something went wrong (NaN) or the speed is crazy, start again from the next sample.
    if (!(kf->d == kf->d) || !(kf->v == kf->v) || kf->v > KALMAN2_MAX_SPEED || kf->v < -KALMAN2_MAX_SPEED) {
        kf->started = false;
        return z;
    }
    return kf->d;
}

float Kalman2_Unseen(const Kalman2Filter *kf)
{
    if (!kf->started) return 0.0f;
    float sum = 0.0f;
    for (unsigned i = 0; i <= KALMAN2_DELAY_SAMPLES; i++) sum += kf->travel[i];
    return sum - kf->travel[kf->head];               // all but the oldest, which the sensor already shows
}
