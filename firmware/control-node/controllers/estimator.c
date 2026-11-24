#include <math.h>
#include "estimator.h"
#include "kalman2_filter.h"
#include "app_handlers.h"
#include "linmot.h"
#include "messages.h"
#include "modbus_registers.h"

static Kalman2Filter kf;
static float targetSpeed; // [mm/s] speed estimate of the filter, + = the target moves away
static uint16_t lastDistanceCount;
static uint16_t estimateCount;
static float estimate;
static float lastPositionMm;
static uint32_t lastTick;

Result HandleEstimator(void)
{
    uint16_t n;
    App_DistanceCount(&n);
    if (n == lastDistanceCount) return RESULT(RES_OK); // no new distance
    lastDistanceCount = n;

    int16_t mm;
    App_DistanceMm(&mm);
    float position;
    LinMot_PositionMm(&position);
    float travel = position - lastPositionMm; // positive firmware travel = towards the target
    lastPositionMm = position;

    // After a gap in the distances or a new zero (calibration, running) the history no longer fits.
    uint32_t now = HAL_GetTick();
    if (now - lastTick > DISTANCE_TIMEOUT_MS || fabsf(travel) > ESTIMATOR_MAX_TRAVEL_MM) Kalman2_Reset(&kf);
    lastTick = now;

    // Hand acceleration sigmaA from register 64, so we can tune it from the PC while running.
    // 0, negative or NaN -> KALMAN2_SIGMA_A_DEFAULT (checked inside the filter).
    float sigmaA;
    Read_Float(REG_KALMAN_SIGMA_A, &sigmaA);
    estimate = Kalman2_Update(&kf, (float)mm, travel, sigmaA);
    targetSpeed = kf.v;
    estimateCount++;
    return Report_Kalman(estimate, kf.Kd);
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
