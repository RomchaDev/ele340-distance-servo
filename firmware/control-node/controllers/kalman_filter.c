#include "kalman_filter.h"

// Sensor noise (one standard deviation) against distance, from the standstill dwells in
// pc-app/calibrations/calibration-20261117-combined.json: voltage std divided by the local slope of
// the sensor curve. Rough, one dwell per point; TODO: measure again with the final setup.
static const float noiseD[]     = { 200.0f, 400.0f, 600.0f, 800.0f, 1000.0f, 1200.0f };
static const float noiseSigma[] = {   0.5f,   1.0f,   2.5f,   6.0f,   10.0f,   18.0f };
#define NOISE_POINTS (sizeof noiseD / sizeof noiseD[0])

float Kalman_SensorR(float d)
{
    float s;
    if (!(d > noiseD[0])) {                 // also NaN
        s = noiseSigma[0];
    } else if (d >= noiseD[NOISE_POINTS - 1u]) {
        s = noiseSigma[NOISE_POINTS - 1u];
    } else {
        unsigned i = 1u;
        while (d > noiseD[i]) i++;
        float t = (d - noiseD[i - 1u]) / (noiseD[i] - noiseD[i - 1u]);
        s = noiseSigma[i - 1u] + t * (noiseSigma[i] - noiseSigma[i - 1u]);
    }
    return s * s;
}

void Kalman_Reset(KalmanFilter *kf)
{
    kf->started = false;
}

float Kalman_Update(KalmanFilter *kf, float y, float travelMm, float q)
{
    if (!(q >= 0.0f)) q = KALMAN_Q_DEFAULT; // NaN or negative from the PC

    if (!kf->started) {                     // first sample: take the measurement, no jump
        kf->x = y;
        kf->P = Kalman_SensorR(y);
        kf->K = 1.0f;
        for (unsigned i = 0; i <= KALMAN_DELAY_SAMPLES; i++) kf->travel[i] = 0.0f;
        kf->head = 0;
        kf->started = true;
        return kf->x;
    }

    // The newest travel goes in, the one from KALMAN_DELAY_SAMPLES samples ago comes out:
    // that is the part of our motion that the measurement shows now.
    // With a delay of 0 that is the newest travel itself.
    kf->travel[kf->head] = travelMm;
    kf->head = (uint8_t)((kf->head + 1u) % (KALMAN_DELAY_SAMPLES + 1u));
    float shown = kf->travel[kf->head];

    // 1. Predict: moving towards the target makes the distance smaller.
    float xPred = kf->x - shown;
    float pPred = kf->P + q;

    // 2. Update with the measurement.
    float r = Kalman_SensorR(xPred);
    kf->K = pPred / (pPred + r);
    kf->x = xPred + kf->K * (y - xPred);
    kf->P = (1.0f - kf->K) * pPred;
    return kf->x;
}
