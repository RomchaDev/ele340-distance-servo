#include "pid_controller.h"
#include "app_handlers.h"

static uint16_t lastCount;

// PID on the measured distance.
Result HandlePidController(void)
{
    uint16_t n;
    App_DistanceCount(&n);
    bool isNew = n != lastCount;
    lastCount = n;
    int16_t mm;
    App_DistanceMm(&mm);
    return Controller_Step(isNew, (float)mm);
}
