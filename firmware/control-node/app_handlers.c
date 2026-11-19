// Handlers of the control node and its application state.

#include <math.h>
#include "app_handlers.h"
#include "messages.h"
#include "stream_messages.h"
#include "estop.h"
#include "linmot.h"
#include "curve.h"
#include "calibration.h"
#include "scheduler.h"
#include "operations_config.h"

typedef enum { MODE_STOPPED = 0, MODE_RUNNING = 1, MODE_CALIBRATING = 3 } Mode;   // = command values

static uint16_t voltage;                    // last sensor voltage at PB1 [0.1 mV]
static uint16_t sampleCount;                // voltage frames received, wraps
static bool isOutOfRange;                   // last converted distance outside the valid range
static uint16_t rangeEvents;
static int16_t distanceMm;
static uint16_t distanceCount;              // valid distances, wraps
static uint32_t distanceTick;               // HAL_GetTick() of the last valid distance
static bool isStartup = true;               // no valid distance yet
static bool isTimeout = true;               // result of the last check, so each timeout is counted once;
                                            // true at start-up, so missing data before the first frame is not counted
static uint16_t distanceTimeouts;
static Acceleration acceleration;
static SensorStatus sensorStatus;
static uint32_t statusTick;                 // HAL_GetTick() of the last valid status frame
static bool isStatusStartup = true;         // no valid status frame yet
static int16_t setpointMm = 500;            // TODO same default as REG_SETPOINT
static Mode mode;
static uint8_t controllerChoice;
static uint16_t strokeMm;                   // 0 = not set by the PC yet
static uint16_t calTarget;                  // calibration target position [0.1 mm]

static Result update_state(void)
{
    return Report_State(estopActive ? 2 : (uint8_t)mode);
}

// Stop, run and calibrate, the same for the PC (command register) and the PA0 button. Running needs
// a stored calibration curve, calibrating the stroke; nothing starts while the e-stop is active.
// Entering calibration takes the LinMot's position as the zero: the drive has homed to its 0 mm.
// Running and calibrating only start from stopped; switching directly between them stops.
// The command register always shows the actual mode.
static Result set_mode(Mode m)
{
    bool calibrated;
    Curve_IsValid(&calibrated);
    bool refused = estopActive
                || (m == MODE_RUNNING && !calibrated)
                || (m == MODE_CALIBRATING && strokeMm == 0)
                || (m != MODE_STOPPED && mode != MODE_STOPPED && m != mode);
    if (refused) m = MODE_STOPPED;

    Result r = RESULT(RES_OK);
    if (m == MODE_CALIBRATING && mode == MODE_STOPPED) {
        calTarget = 0;
        r = Result_First(r, Report_CalibrationTarget(0));
        r = Result_First(r, LinMot_SetZero());
        r = Result_First(r, LinMot_SetLimits(0.0f, (float)(strokeMm - CAL_END_MARGIN_MM)));
    }
    Mode old = mode;
    mode = m;
    if (m == MODE_STOPPED) r = Result_First(r, LinMot_Stop());
    else if (old == MODE_STOPPED) r = Result_First(r, LinMot_Start());   // not again: Start resets the ramp
    r = Result_First(r, Report_Command((uint16_t)m));  // PC reads it back; not a write from the PC
    return Result_First(r, update_state());
}

// ---------------------------------------------------------------- RS-422 stream

// Every voltage is shown to the PC (calibration). A distance exists only with a stored curve and
// inside the valid range; otherwise the distance ages and the controller stops on the timeout.
Result HandleVoltage(const StreamFrame *frame)         // MSG_VOLTAGE
{
    Result r = Decode_Voltage(frame, &voltage);
    if (r.code != RES_OK) return r;
    sampleCount++;
    r = Report_Voltage(voltage, sampleCount);

    float mm;
    if (Curve_Convert(voltage / 10000.0f, &mm).code != RES_OK) return r;   // not calibrated
    bool outOfRange = !(mm >= DISTANCE_MIN_MM && mm <= DISTANCE_MAX_MM);
    if (outOfRange && !isOutOfRange) rangeEvents++;     // counted once per event, not per frame
    isOutOfRange = outOfRange;
    if (outOfRange) return r;

    distanceMm = (int16_t)lroundf(mm);
    distanceCount++;
    distanceTick = HAL_GetTick();
    isStartup = false;
    r = Result_First(r, Report_Distance(distanceMm));
    return Result_First(r, Report_Deviation((int16_t)(distanceMm - setpointMm)));
}

Result HandleAcceleration(const StreamFrame *frame)    // MSG_ACCELERATION
{
    Result r = Decode_Acceleration(frame, &acceleration);   // TODO: input of the estimator
    if (r.code != RES_OK) return r;
    return Report_Acceleration(&acceleration);
}

Result HandleSensorStatus(const StreamFrame *frame)    // MSG_SENSOR_STATUS
{
    Result r = Decode_SensorStatus(frame, &sensorStatus);   // shown by the health check
    if (r.code != RES_OK) return r;
    statusTick = HAL_GetTick();
    isStatusStartup = false;
    return RESULT(RES_OK);
}

// ---------------------------------------------------------------- Modbus register operations
// Act on values written by the PC; the values were checked before they were stored.

Result HandleSetpoint(uint16_t value)
{
    setpointMm = (int16_t)value;
    return RESULT(RES_OK);
}

Result HandleCommand(uint16_t value)
{
    return set_mode((Mode)value);
}

// Only the chosen controller variant runs; they share the PID state, so switching while running
// does not jump. 1 (linearised) does not exist yet and runs the plain PID.
Result HandleController(uint16_t value)
{
    controllerChoice = (uint8_t)value;
#ifndef TEST_BUILD                          // the test operation lists have no controllers
    bool kalman = value == CONTROLLER_KALMAN;
    Result r = SetOperationEnabled(OP_ID_PID_CONTROLLER, !kalman);
    return Result_First(r, SetOperationEnabled(OP_ID_PID_KALMAN_CONTROLLER, kalman));
#else
    return RESULT(RES_OK);
#endif
}

Result HandleStroke(uint16_t value)
{
    strokeMm = value;                       // used when calibration mode is entered
    return RESULT(RES_OK);
}

Result HandleCalibrationTarget(uint16_t value)
{
    calTarget = value;
    return RESULT(RES_OK);
}

// Writing the coefficient count stores the whole curve, which the PC has written before or in
// the same request. Only while stopped: the flash write blocks the CPU. A refused or invalid
// curve is replaced in the registers by the curve in use, so the PC sees what is stored.
Result HandleCurve(uint16_t count)
{
    Result r = RESULT(RES_DISABLED);
    if (mode == MODE_STOPPED) {
        Curve c;
        Read_Curve(count, &c);
        r = Curve_Store(&c);
    }
    Curve used;
    Curve_Get(&used);
    return Result_First(r, Report_Curve(&used));
}

// ---------------------------------------------------------------- GPIO

// Discovery USER button (PA0): each press starts or stops, like the PC command; it also ends a calibration.
Result HandleStartStopButton(bool pressed)
{
    return pressed ? set_mode(mode == MODE_STOPPED ? MODE_RUNNING : MODE_STOPPED) : RESULT(RES_OK);
}

// The stop itself is the EXTI interrupt (estop.c). This sets the servo to stopped, so it does not
// restart by itself, and clears the latch once SW1 is released.
Result HandleEstopState(bool pressed)
{
    Result r = RESULT(RES_OK);
    if (estopActive && mode != MODE_STOPPED) r = set_mode(MODE_STOPPED);
    if (estopActive && !pressed) r = Result_First(r, Estop_Clear());
    return Result_First(r, update_state());
}

// ---------------------------------------------------------------- state for the controller

Result App_DistanceMm(int16_t *out)        { *out = distanceMm;       return RESULT(RES_OK); }
Result App_DistanceCount(uint16_t *out)    { *out = distanceCount;    return RESULT(RES_OK); }
Result App_Acceleration(Acceleration *out) { *out = acceleration;     return RESULT(RES_OK); }
Result App_SensorStatus(SensorStatus *out) { *out = sensorStatus;     return RESULT(RES_OK); }
Result App_IsOutOfRange(bool *out)         { *out = isOutOfRange;     return RESULT(RES_OK); }
Result App_RangeEvents(uint16_t *out)      { *out = rangeEvents;      return RESULT(RES_OK); }
Result App_DistanceTimeouts(uint16_t *out) { *out = distanceTimeouts; return RESULT(RES_OK); }
Result App_SetpointMm(int16_t *out)        { *out = setpointMm;       return RESULT(RES_OK); }
Result App_IsRunning(bool *out)            { *out = mode == MODE_RUNNING && !estopActive; return RESULT(RES_OK); }
Result App_IsCalibrating(bool *out)        { *out = mode == MODE_CALIBRATING && !estopActive; return RESULT(RES_OK); }
Result App_CalibrationTarget(uint16_t *out) { *out = calTarget;      return RESULT(RES_OK); }

Result App_StopCalibration(void)
{
    return (mode == MODE_CALIBRATING) ? set_mode(MODE_STOPPED) : RESULT(RES_OK);
}

// The status comes every 50 ms, whatever the distance.
Result App_IsSensorLinkLost(bool *out)
{
    *out = isStatusStartup || HAL_GetTick() - statusTick > SENSOR_LINK_TIMEOUT_MS;
    return RESULT(RES_OK);
}

// Unsigned subtraction keeps the age correct when the tick wraps (after 49.7 days).
Result App_IsDistanceTimeout(bool *out)
{
    uint32_t age = HAL_GetTick() - distanceTick;
    bool timeout = isStartup || age > DISTANCE_TIMEOUT_MS;
    if (timeout && !isTimeout) distanceTimeouts++;
    isTimeout = timeout;
    *out = timeout;
    return RESULT(RES_OK);
}

// In calibration mode the calibration operation drives the LinMot, so the controllers' commands are ignored.
Result App_SetSpeedCommand(float speed)
{
    if (mode == MODE_CALIBRATING) return RESULT(RES_OK);     // the calibration drives the LinMot; not a failed run
    bool on;
    App_IsRunning(&on);
    Result r = Report_SpeedCommand(on ? speed : 0.0f);
    return Result_First(r, on ? LinMot_SetSpeed(speed) : LinMot_Stop());
}
