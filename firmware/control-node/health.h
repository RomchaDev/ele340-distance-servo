// Health check of the control node: turns error counters and timeouts into the diagnostic
// registers and the two status LEDs. Runs as a task operation, last in the operation list.

#ifndef HEALTH_H
#define HEALTH_H

#include <stdbool.h>
#include "result.h"

#define HEALTH_PERIOD_MS 100u

Result HandleHealthCheck(void);
Result Health_IsPcConnected(bool *out);    // a request within PC_LINK_TIMEOUT_MS, as of the last check

#endif
