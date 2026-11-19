// Controller variants (REG_CONTROLLER), each a task operation; only the chosen one is enabled.
// They differ only in the distance the PID gets (controller_common.c does the rest):
//   0 = PID on the measured distance
//   2 = PID on the Kalman estimate (estimator.c)

#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include "result.h"
#include "controller_common.h"

#define PID_PERIOD_MS CONTROLLER_PERIOD_MS

Result HandlePidController(void);           // measured distance
Result HandlePidKalmanController(void);     // Kalman estimate

#endif
