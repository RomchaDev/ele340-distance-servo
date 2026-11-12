// PID controller: distance -> speed command. Runs as a task operation (MakeTaskOperation).

#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include "result.h"

#define PID_PERIOD_MS 5u                    // TODO: from the control design

Result HandlePidController(void);

#endif
