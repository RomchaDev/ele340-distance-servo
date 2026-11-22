// Distance estimator: runs the Kalman filter on every new distance, in every mode, so the PC can
// always compare the raw and the filtered distance (registers REG_KALMAN_DISTANCE, REG_KALMAN_GAIN),
// whichever controller is active. The Kalman controller uses its estimate.
// Task operation, period 1 ms, before the controllers.

#ifndef ESTIMATOR_H
#define ESTIMATOR_H

#include <stdint.h>
#include "result.h"

#define ESTIMATOR_PERIOD_MS 1u
#define ESTIMATOR_MAX_TRAVEL_MM 5.0f        // per sample; more = a new zero was taken, start again
#define ESTIMATOR_TWO_STATE 1     // 1 = two-state Kalman filter (distance + target speed), 0 = one-state filter

Result HandleEstimator(void);
Result Estimator_DistanceMm(float *mm, uint16_t *count);   // count: +1 per estimate, wraps
Result Estimator_TargetSpeed(float *mmS);               // two-state filter: target speed [mm/s], + = moving away

#endif
