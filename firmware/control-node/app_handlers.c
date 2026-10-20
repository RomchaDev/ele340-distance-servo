// Handlers of the control node and its application state.

#include "app_handlers.h"
#include "messages.h"
#include "stream_messages.h"
#include "estop.h"
#include "linmot.h"

static int16_t distanceMm;
static uint32_t distanceTick;               // HAL_GetTick() of the last valid distance frame
static bool isStartup = true;               // no valid distance frame yet
static bool isTimeout = true;               // result of the last check, so each timeout is counted once;
                                            // true at start-up, so missing data before the first frame is not counted
static uint16_t distanceTimeouts;
static Acceleration acceleration;
static SensorStatus sensorStatus;
static int16_t setpointMm = 500;            // TODO same default as REG_SETPOINT
static bool running;
static uint8_t controllerChoice;

static void update_state(void)
{
    Report_State(estopActive ? 2 : (running ? 1 : 0));
}

// Start/stop, the same for the PC (command register) and the PA0 button. Starting is refused
// while the emergency stop is active. The command register always shows the actual state.
static void set_running(bool on)
{
    running = on && !estopActive;
    if (running) LinMot_Start();
    else LinMot_Stop();
    Report_Command(running ? 1 : 0);        // PC reads it back; not a write from the PC
    update_state();
}

// ---------------------------------------------------------------- RS-422 stream

void HandleDistance(const StreamFrame *frame)          // MSG_DISTANCE
{
    if (!Decode_Distance(frame, &distanceMm)) return;
    distanceTick = HAL_GetTick();
    isStartup = false;

    Report_Distance(distanceMm);
    Report_Deviation((int16_t)(distanceMm - setpointMm));
}

void HandleAcceleration(const StreamFrame *frame)      // MSG_ACCELERATION
{
    if (!Decode_Acceleration(frame, &acceleration)) return; // TODO: input of the estimator
    Report_Acceleration(&acceleration);
}

void HandleSensorStatus(const StreamFrame *frame)      // MSG_SENSOR_STATUS
{
    Decode_SensorStatus(frame, &sensorStatus);              // shown by the health check
}

// ---------------------------------------------------------------- Modbus register operations
// Act on values written by the PC; the values were checked before they were stored.

void HandleSetpoint(uint16_t value)
{
    setpointMm = (int16_t)value;
}

void HandleCommand(uint16_t value)
{
    set_running(value == 1);
}

void HandleController(uint16_t value)
{
    controllerChoice = (uint8_t)value;
    // TODO: SetOperationEnabled() so that only the chosen controller variant runs
}

// ---------------------------------------------------------------- GPIO

// Discovery USER button (PA0): each press toggles start/stop, like the PC command.
void HandleStartStopButton(bool pressed)
{
    if (pressed) set_running(!running);
}

// The stop itself is the EXTI interrupt (estop.c). This sets the servo to stopped, so it does not
// restart by itself, and clears the latch once SW1 is released.
void HandleEstopState(bool pressed)
{
    if (estopActive && running) set_running(false);
    if (estopActive && !pressed) Estop_Clear();
    update_state();
}

// ---------------------------------------------------------------- state for the controller

int16_t App_DistanceMm(void) { return distanceMm; }
Acceleration App_Acceleration(void) { return acceleration; }
SensorStatus App_SensorStatus(void) { return sensorStatus; }
uint16_t App_DistanceTimeouts(void) { return distanceTimeouts; }

// Unsigned subtraction keeps the age correct when the tick wraps (after 49.7 days).
bool App_IsDistanceTimeout(void)
{
    bool timeout = isStartup || (uint32_t)(HAL_GetTick() - distanceTick) > DISTANCE_TIMEOUT_MS;
    if (timeout && !isTimeout) distanceTimeouts++;
    isTimeout = timeout;
    return timeout;
}

int16_t App_SetpointMm(void) { return setpointMm; }
bool App_IsRunning(void)     { return running && !estopActive; }

void App_SetSpeedCommand(float speed)
{
    if (App_IsRunning()) LinMot_SetSpeed(speed);
    else LinMot_Stop();
}
