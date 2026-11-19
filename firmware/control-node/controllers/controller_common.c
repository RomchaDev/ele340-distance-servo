#include "controller_common.h"
#include "pid_core.h"
#include "app_handlers.h"
#include "linmot.h"
#include "messages.h"
#include "modbus_registers.h"

static PidState pid = { .reset = true };

// Read on every computation, so the PC can change them while running.
static void read_params(PidParams *p)
{
    Read_Float(REG_PID_KP, &p->kp);
    Read_Float(REG_PID_TI, &p->ti);
    Read_Float(REG_PID_TD, &p->td);
    Read_Float(REG_PID_TF, &p->tf);
    Read_Float(REG_PID_B,  &p->b);
    p->uMax = LINMOT_MAX_SPEED_MM_S;
    Pid_Sanitise(p);
}

Result Controller_Step(bool isNewSample, float y)
{
    bool timeout, running;
    App_IsDistanceTimeout(&timeout);        // stale distance: stop until new data
    App_IsRunning(&running);
    if (!running || timeout) {
        Pid_Reset(&pid);
        return App_SetSpeedCommand(0.0f);
    }
    if (!isNewSample) return RESULT(RES_OK);

    int16_t setpointMm;
    App_SetpointMm(&setpointMm);
    PidParams p;
    read_params(&p);
    return App_SetSpeedCommand(Pid_Compute(&pid, &p, y, (float)setpointMm));
}
