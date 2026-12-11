// Two-state Kalman filter (by Artem): distance to the target and the target's speed. The target is moved by
// hand; a filter that knows only the distance lags a moving target, this one also estimates its speed.
//
// State:  x = [d; v]   distance [mm]; target speed [mm/s], positive = away from us
// Input:  u = travel   own LinMot travel since the last sample, x K [mm], positive = towards the target
// Output: z = d + sensor noise
//
//   d_k = d_(k-1) + Ts v_(k-1) - travel_k        A = [1 Ts; 0 1], B = [-1; 0], H = [1 0]
//   v_k = v_(k-1)
//
// Q from the hand's random acceleration (std sigmaA): Q = sigmaA^2 [Ts^4/4 Ts^3/2; Ts^3/2 Ts^2].
// R: sensor noise, growing with the distance (table in kalman2_filter.c).
// The sensor shows the distance KALMAN2_DELAY_SAMPLES late, so the own travel enters through a ring buffer
// with the same delay. No HAL.

#ifndef KALMAN2_FILTER_H
#define KALMAN2_FILTER_H

#include <stdbool.h>
#include <stdint.h>

#define KALMAN2_TS_S 0.010f             // sample time [s], one new distance every 10 ms
#define KALMAN2_DELAY_SAMPLES 7u        // 70 ms: 48 ms dead time + mean age of the sensor's held reading
#define KALMAN2_SIGMA_A_DEFAULT 300.0f  // hand acceleration [mm/s^2]
#define KALMAN2_R_SCALE 4.0f            // the sensor holds each reading ~4 frames: they are not independent
#define KALMAN2_MANEUVER_NU 1.0f        // averaged innovation [std] beyond which the hand starts or stops ...
#define KALMAN2_MANEUVER_GAIN 15.0f     // ... and sigmaA is raised this much
#define KALMAN2_NU_ALPHA 0.3f           // innovation averaging, ~3 samples
#define KALMAN2_GATE 3.0f               // innovation limit [std]: glitches
#define KALMAN2_SIGMA_V_START 200.0f    // initial speed uncertainty [mm/s]
#define KALMAN2_MAX_SPEED 2000.0f       // beyond this the filter restarts [mm/s]

typedef struct {
    float d;                                  // estimated distance [mm]
    float v;                                  // estimated target speed [mm/s]
    float p11, p12, p22;                      // covariance P (symmetric)
    float Kd, Kv;                             // last gain
    float nu;                                 // averaged innovation [std]
    float travel[KALMAN2_DELAY_SAMPLES + 1u]; // own travel per sample [mm], delay ring
    uint8_t head;
    bool started;                             // false: the next measurement restarts the filter
} Kalman2Filter;

void Kalman2_Reset(Kalman2Filter *kf);    // the next update starts from the measurement
float Kalman2_SensorR(float distanceMm);  // sensor noise variance R(d) [mm^2]

// One sample; sigmaA <= 0 or NaN: default. Returns d; the speed is kf->v.
float Kalman2_Update(Kalman2Filter *kf, float z, float travelMm, float sigmaA);


#endif
