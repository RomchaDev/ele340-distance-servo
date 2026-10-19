#include <stdbool.h>
#include "pid_controller.h"
#include "app_handlers.h"

#define PID_KP 1.0f                         // TODO: gains from the control design
#define PID_KI 0.1f
#define PID_KD 0.0f

static float integral;
static float lastDistance;

// The newest distance comes from the stream operations, which run every 1 ms
void HandlePidController(void)
{
    bool timeout = App_IsDistanceTimeout(); // stale distance: stop until a new one arrives
    if (!App_IsRunning() || timeout) {
        integral = 0.0f;
        App_SetSpeedCommand(0.0f);
        return;
    }

    const float dt = PID_PERIOD_MS / 1000.0f;
    float distance = (float)App_DistanceMm();
    float error = distance - (float)App_SetpointMm();

    integral += error * dt;

    float derivative = (distance - lastDistance) / dt;
    lastDistance = distance;

    float output = PID_KP * error + PID_KI * integral + PID_KD * derivative;   // TODO: limits, anti-windup, D-term filtering
    App_SetSpeedCommand(output);
}
