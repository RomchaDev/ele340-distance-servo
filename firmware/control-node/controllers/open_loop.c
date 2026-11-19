#include <math.h>
#include "open_loop.h"
#include "app_handlers.h"
#include "health.h"
#include "linmot.h"
#include "messages.h"
#include "build_config.h"

#ifndef TEST_BUILD                          // uses the health check of the real operation list

// LinMot_SetSpeed ramps to the test speed at LINMOT_MAX_ACCEL_MM_S2 and brakes before the soft
// limits, so a run ends by itself at the end of the stroke and a negative speed returns to the zero.
Result HandleOpenLoop(void)
{
    bool openLoop, pcConnected;
    App_IsOpenLoop(&openLoop);
    if (!openLoop) return RESULT(RES_OK);

    float mm;
    LinMot_PositionMm(&mm);
    Result r = Report_LinMotPosition((int16_t)lroundf(mm * 10.0f));

    Health_IsPcConnected(&pcConnected);
    if (!pcConnected) {                     // nobody records the run any more: stop it
        App_StopOpenLoop();
        return (Result){ .code = RES_ERR_LINK, .err = 1 };
    }

    int16_t speed;
    App_TestSpeed(&speed);
    r = Result_First(r, Report_SpeedCommand(speed));
    return Result_First(r, LinMot_SetSpeed((float)speed));
}

#endif
