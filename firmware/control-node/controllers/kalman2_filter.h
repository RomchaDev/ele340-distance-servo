// Kalman filter with two states: the distance to the target and the speed of the target.
//
// Why two states: the target is moved by hand. A filter that only knows the distance thinks the
// target stands still, so when the target moves, the estimate lags behind. Here the model also
// knows the target speed v, so it can predict where the target goes, and the filter finds v by
// itself from the distance measurements (we do not measure the speed).
//
// State:  x = [ d ]   distance sensor -> target [mm]
//             [ v ]   target speed [mm/s], positive = the target moves away from us
// Input:  u = travel  how far the LinMot moved since the last sample [mm], positive = towards the target
// Output: z = d + sensor noise
//
// Model (one sample, Ts = 10 ms):
//   d_k = d_(k-1) + Ts * v_(k-1) - travel_k     the target moved Ts*v, we moved travel
//   v_k = v_(k-1)                               the hand keeps about the same speed
//
//   A = [ 1  Ts ]    B = [ -1 ]    H = [ 1  0 ]
//       [ 0  1  ]        [  0 ]
//
// Q comes from the hand acceleration a (random, standard deviation sigmaA):
// during one sample a moves the distance by a*Ts^2/2 and changes the speed by a*Ts, so
//   Q = sigmaA^2 * [ Ts^4/4  Ts^3/2 ]
//                  [ Ts^3/2  Ts^2   ]
// R is the sensor noise, which grows with the distance (table in kalman2_filter.c).
//
// Sensor delay: the sensor shows the distance KALMAN2_DELAY_SAMPLES samples late (sensor update,
// MAX7407, ADC, RS-422). So our own LinMot travel goes through a small ring buffer and enters the
// prediction with the same delay, when the sensor sees it.
//
// Pure C without HAL, so it also runs in the host tests (firmware/host-tests).

#ifndef KALMAN2_FILTER_H
#define KALMAN2_FILTER_H

#include <stdbool.h>
#include <stdint.h>

#define KALMAN2_TS_S 0.010f             // sample time [s], one new distance every 10 ms
#define KALMAN2_DELAY_SAMPLES 5u        // TODO: round(tau / Ts) from the step test (tau 50-80 ms)
#define KALMAN2_SIGMA_A_DEFAULT 1000.0f // hand acceleration [mm/s^2]: 0 -> 100 mm/s in 0.1 s; tune on the rig (register 64)
#define KALMAN2_SIGMA_V_START 200.0f    // [mm/s] at start we do not know the speed, it can be about +-200 mm/s
#define KALMAN2_MAX_SPEED 2000.0f       // [mm/s] safety limit for the speed estimate

typedef struct {
    float d;                                  // estimated distance [mm]
    float v;                                  // estimated target speed [mm/s]
    float p11, p12, p22;                      // P matrix (uncertainty of the estimate), symmetric so p21 = p12
    float Kd, Kv;                             // last Kalman gain: Kd for the distance (0..1), Kv for the speed [1/s]
    float travel[KALMAN2_DELAY_SAMPLES + 1u]; // LinMot travel per sample [mm], ring buffer for the delay
    uint8_t head;                             // next place to write in the ring buffer
    bool started;                             // false = the next measurement starts the filter again
} Kalman2Filter;

void Kalman2_Reset(Kalman2Filter *kf);    // the next update starts from the measurement
float Kalman2_SensorR(float distanceMm);  // sensor noise variance R(d) [mm^2]

// One sample: z = measured distance [mm], travelMm = LinMot travel since the last sample [mm]
// (positive towards the target), sigmaA = hand acceleration [mm/s^2] (0, negative or NaN -> default).
// Returns the estimated distance [mm]. The speed estimate is in kf->v.
float Kalman2_Update(Kalman2Filter *kf, float z, float travelMm, float sigmaA);

#endif
