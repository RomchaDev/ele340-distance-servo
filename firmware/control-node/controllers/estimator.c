#include <math.h>
#include "estimator.h"
#include "kalman_filter.h"
#include "kalman2_filter.h"
#include "app_handlers.h"
#include "linmot.h"
#include "messages.h"
#include "modbus_registers.h"

// ESTIMATOR_TWO_STATE (estimator.h) chooses the filter:
// 1 = two states, distance + target speed (kalman2_filter.c), 0 = one state (kalman_filter.c)
#if ESTIMATOR_TWO_STATE
static Kalman2Filter kf;
#else
static KalmanFilter kf;
#endif
static float targetSpeed;    // [mm/s] from the two-state filter (always 0 with the one-state filter)
static uint16_t lastDistanceCount;
static uint16_t estimateCount;
static float estimate;
static float lastPositionMm;
static uint32_t lastTick;

static void reset_filter(void)
{
#if ESTIMATOR_TWO_STATE
    Kalman2_Reset(&kf);
#else
    Kalman_Reset(&kf);
#endif
}

Result HandleEstimator(void)
{
    uint16_t n;
    App_DistanceCount(&n);
    if (n == lastDistanceCount) return RESULT(RES_OK);     // no new distance
    lastDistanceCount = n;

    int16_t mm;
    App_DistanceMm(&mm);
    float position;
    LinMot_PositionMm(&position);
    float travel = position - lastPositionMm;       // positive firmware travel = towards the target
    lastPositionMm = position;

    // After a gap in the distances or a new zero (calibration, running) the history no longer fits.
    uint32_t now = HAL_GetTick();
    if (now - lastTick > DISTANCE_TIMEOUT_MS || fabsf(travel) > ESTIMATOR_MAX_TRAVEL_MM) reset_filter();
    lastTick = now;

#if ESTIMATOR_TWO_STATE
    // Register 64 (Q) is not used here: the two-state filter gets its Q from the hand acceleration.
    estimate = Kalman2_Update(&kf, (float)mm, travel, KALMAN2_SIGMA_A_DEFAULT);
    targetSpeed = kf.v;
    estimateCount++;
    return Report_Kalman(estimate, kf.Kd);
#else
    float q;
    Read_Float(REG_KALMAN_Q, &q);
    estimate = Kalman_Update(&kf, (float)mm, travel, q);
    estimateCount++;
    return Report_Kalman(estimate, kf.K);
#endif
}

Result Estimator_DistanceMm(float *mm, uint16_t *count)
{
    *mm = estimate;
    *count = estimateCount;
    return RESULT(RES_OK);
}

Result Estimator_TargetSpeed(float *mmS)
{
    *mmS = targetSpeed;
    return RESULT(RES_OK);
}
