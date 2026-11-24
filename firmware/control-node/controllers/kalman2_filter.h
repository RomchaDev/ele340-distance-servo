// Kalman filter with two states: the distance to the target and the speed of the target.
// Written by Artem (branch firmware/artem-kalman-2state); ported with: the input travel scaled by the
// plant gain K by the caller, the delay from the measured dead time, R scaled for the sensor's hold, and
// Kalman2_Unseen() for the projection to now (pid_controller.c).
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
#define KALMAN2_DELAY_SAMPLES 7u        // 70 ms: the step test's 48 ms after the pulses plus the mean age of the sensor's
                                        // held reading (~19 ms); fits the fixed-target steps on the rig best (2026-11-24)
#define KALMAN2_SIGMA_A_DEFAULT 300.0f  // hand acceleration [mm/s^2]: calm/responsive trade-off (simulation 2026-11-24);
                                        // tuned on the rig through registers 60-61
#define KALMAN2_R_SCALE 4.0f            // the sensor holds each reading for ~4 frames (not independent), and while the
                                        // slider moves the readings are noisier; x2 shook the speed estimate on the rig
#define KALMAN2_MANEUVER_NU 1.0f        // the averaged innovation beyond 1 standard deviation: the hand starts or stops,
#define KALMAN2_MANEUVER_GAIN 15.0f     // so sigmaA is raised this much for the sample and the speed follows at once
#define KALMAN2_NU_ALPHA 0.3f           // averaging of the innovation, about 3 samples
#define KALMAN2_GATE 3.0f               // an innovation is limited to this many standard deviations (glitches)
#define KALMAN2_SIGMA_V_START 200.0f    // [mm/s] at start we do not know the speed, it can be about +-200 mm/s
#define KALMAN2_MAX_SPEED 2000.0f       // [mm/s] safety limit for the speed estimate

typedef struct {
    float d;                                  // estimated distance [mm]
    float v;                                  // estimated target speed [mm/s]
    float p11, p12, p22;                      // P matrix (uncertainty of the estimate), symmetric so p21 = p12
    float Kd, Kv;                             // last Kalman gain: Kd for the distance (0..1), Kv for the speed [1/s]
    float nu;                                 // innovation in standard deviations, averaged (maneuver detection)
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

// The own travel of the last KALMAN2_DELAY_SAMPLES samples, which the sensor does not show yet [mm]:
// the estimate projected to now is d + v * tau - Kalman2_Unseen().
float Kalman2_Unseen(const Kalman2Filter *kf);

#endif
