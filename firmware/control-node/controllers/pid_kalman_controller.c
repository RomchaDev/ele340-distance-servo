#include "pid_controller.h"
#include "estimator.h"

static uint16_t lastCount;

// PID on the Kalman estimate; the estimator runs before this operation in the same pass.
Result HandlePidKalmanController(void)
{
    float mm;
    uint16_t n;
    Estimator_DistanceMm(&mm, &n);
    bool isNew = n != lastCount;
    lastCount = n;
    return Controller_Step(isNew, mm);
}
