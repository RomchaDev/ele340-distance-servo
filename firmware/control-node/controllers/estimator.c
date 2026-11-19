#include <math.h>
#include "estimator.h"
#include "kalman_filter.h"
#include "app_handlers.h"
#include "linmot.h"
#include "messages.h"
#include "modbus_registers.h"

static KalmanFilter kf;
static uint16_t lastDistanceCount;
static uint16_t estimateCount;
static float estimate;
static float lastPositionMm;
static uint32_t lastTick;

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
    if (now - lastTick > DISTANCE_TIMEOUT_MS || fabsf(travel) > ESTIMATOR_MAX_TRAVEL_MM) Kalman_Reset(&kf);
    lastTick = now;

    float q;
    Read_Float(REG_KALMAN_Q, &q);
    estimate = Kalman_Update(&kf, (float)mm, travel, q);
    estimateCount++;
    return Report_Kalman(estimate, kf.K);
}

Result Estimator_DistanceMm(float *mm, uint16_t *count)
{
    *mm = estimate;
    *count = estimateCount;
    return RESULT(RES_OK);
}
