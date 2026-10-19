// Health check of the control node: turns error counters and timeouts into the diagnostic
// registers and the two status LEDs. Runs as a task operation, last in the operation list.

#ifndef HEALTH_H
#define HEALTH_H

#define HEALTH_PERIOD_MS 100u

void HandleHealthCheck(void);

#endif
