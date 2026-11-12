#include <math.h>
#include "calibration.h"
#include "app_handlers.h"
#include "health.h"
#include "linmot.h"
#include "messages.h"
#include "build_config.h"

#ifndef TEST_BUILD                          // uses the health check of the real operation list

#define CAL_SPEED_MM_S  20.0f               // travel speed between two positions
#define CAL_ACCEL_MM_S2 200.0f              // brakes earlier than the LinMot ramp allows, no overshoot
#define CAL_GAIN_PER_S  20.0f               // last part of the approach: speed = gain x remaining distance

Result HandleCalibration(void)
{
    float mm;
    LinMot_PositionMm(&mm);
    Result r = Report_LinMotPosition((int16_t)lroundf(mm * 10.0f));

    bool calibrating, pcConnected;
    App_IsCalibrating(&calibrating);
    if (!calibrating) return r;
    Health_IsPcConnected(&pcConnected);
    if (!pcConnected) {                     // nobody records the sweep any more: stop it
        App_StopCalibration();
        return (Result){ .code = RES_ERR_LINK, .err = 1 };
    }

    uint16_t target;                        // [0.1 mm], checked against the stroke by the register validator
    App_CalibrationTarget(&target);
    float e = target / 10.0f - mm;
    float v = fminf(CAL_SPEED_MM_S, fminf(sqrtf(2.0f * CAL_ACCEL_MM_S2 * fabsf(e)), CAL_GAIN_PER_S * fabsf(e)));
    return Result_First(r, LinMot_SetSpeed(e > 0.0f ? v : -v));
}

#endif
