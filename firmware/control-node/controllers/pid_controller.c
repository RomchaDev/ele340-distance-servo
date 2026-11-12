#include <stdbool.h>
#include "pid_controller.h"
#include "app_handlers.h"

#define PID_KP 1.0f                         // TODO: gains from the control design
#define PID_KI 0.1f
#define PID_KD 0.0f

static float integral;
static float lastDistance;

// The newest distance comes from the stream operations, which run every 1 ms
Result HandlePidController(void)
{
    bool timeout, running;
    App_IsDistanceTimeout(&timeout);        // stale distance: stop until new data
    App_IsRunning(&running);
    if (!running || timeout) {
        integral = 0.0f;
        return App_SetSpeedCommand(0.0f);
    }

    int16_t distanceMm, setpointMm;
    App_DistanceMm(&distanceMm);
    App_SetpointMm(&setpointMm);
    const float dt = PID_PERIOD_MS / 1000.0f;
    float distance = (float)distanceMm;
    float error = distance - (float)setpointMm;

    integral += error * dt;

    float derivative = (distance - lastDistance) / dt;
    lastDistance = distance;

    float output = PID_KP * error + PID_KI * integral + PID_KD * derivative;   // TODO: limits, anti-windup, D-term filtering
    return App_SetSpeedCommand(output);
}
