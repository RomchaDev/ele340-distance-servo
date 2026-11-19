// Kalman filter for the measured distance, one state: the distance sensor -> target [mm].
// Model: the target stands still, so the distance changes only by the LinMot's own travel, which the
// pulse counter knows exactly. The measurement shows the distance KALMAN_DELAY_SAMPLES samples late
// (sensor update, MAX7407, ADC, RS-422), so the travel enters the prediction with the same delay.
// Q covers what the model does not know (a moving target), R(d) the sensor noise.
// Pure C without HAL, so it also runs in the host test (firmware/host-tests).

#ifndef KALMAN_FILTER_H
#define KALMAN_FILTER_H

#include <stdbool.h>
#include <stdint.h>

#define KALMAN_DELAY_SAMPLES 5u             // TODO: round(tau / Ts) from the step test (plan 4: tau 50-80 ms, Ts 10 ms)
#define KALMAN_Q_DEFAULT     0.25f          // [mm^2] per sample: target speed 50 mm/s * 10 ms, squared; tune on the rig

typedef struct {
    float x;                                // estimated distance [mm]
    float P;                                // variance of the estimate [mm^2]
    float K;                                // last Kalman gain 0..1: 0 = model only, 1 = sensor only
    float travel[KALMAN_DELAY_SAMPLES + 1u];   // LinMot travel per sample [mm], ring buffer
    uint8_t head;                           // next entry to write
    bool started;
} KalmanFilter;

void  Kalman_Reset(KalmanFilter *kf);       // the next update starts from the measurement
float Kalman_SensorR(float distanceMm);     // sensor noise variance R(d) [mm^2]

// One sample: y = measured distance [mm]; travelMm = how far the LinMot moved since the last sample,
// positive towards the target; q = process noise [mm^2] (KALMAN_Q_DEFAULT or from the PC).
// Returns the estimated distance [mm].
float Kalman_Update(KalmanFilter *kf, float y, float travelMm, float q);

#endif
