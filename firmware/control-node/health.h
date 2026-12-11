// Health check of the control node: turns counters and timeouts into the diagnostic registers and the
// error bits (errors.h), stops the servo on a blocking error and drives the status LEDs. Runs as a task
// operation, last in the operation list.

#ifndef HEALTH_H
#define HEALTH_H

#include <stdbool.h>
#include "result.h"

#define HEALTH_PERIOD_MS 100u

Result Health_Init(void);                  // the status LEDs not set up by CubeMX
Result HandleHealthCheck(void);
Result Health_IsPcConnected(bool *out);    // a request within PC_LINK_TIMEOUT_MS, as of the last check

#endif
