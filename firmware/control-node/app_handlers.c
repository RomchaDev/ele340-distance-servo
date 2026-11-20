// Handlers of the control node and its application state.

#include <math.h>
#include "app_handlers.h"
#include "messages.h"
#include "stream_messages.h"
#include "estop.h"
#include "linmot.h"
#include "curve.h"
#include "calibration.h"
#include "recorder.h"

typedef enum { MODE_STOPPED = 0, MODE_RUNNING = 1, MODE_CALIBRATING = 3, MODE_OPEN_LOOP = 4 } Mode;   // = command values

static uint16_t voltage;                    // last sensor voltage at PB1 [0.1 mV]
static uint16_t sampleCount;                // voltage frames received, wraps
static bool isOutOfRange;                   // last converted distance outside the valid range
static uint16_t rangeEvents;
static int16_t distanceMm;
static uint32_t distanceTick;               // HAL_GetTick() of the last valid distance
static bool isStartup = true;               // no valid distance yet
static bool isTimeout = true;               // result of the last check, so each timeout is counted once;
                                            // true at start-up, so missing data before the first frame is not counted
static uint16_t distanceTimeouts;
static Acceleration acceleration;
static SensorStatus sensorStatus;
static uint32_t statusTick;                 // HAL_GetTick() of the last valid status frame
static bool isStatusStartup = true;         // no valid status frame yet
static uint16_t distanceCount;              // valid distances so far, wraps; the PID runs once per new one
static int16_t setpointMm = 500;            // same default as REG_SETPOINT
static Mode mode;
static uint8_t controllerChoice = 1;        // = the default of REG_CONTROLLER: the predictor
static uint16_t strokeMm;                   // 0 = not set by the PC yet
static uint16_t calTarget;                  // calibration target position [0.1 mm]
static int16_t testSpeed;                   // open-loop test speed [mm/s]

static Result update_state(void)
{
    return Report_State(estopActive ? 2 : (uint8_t)mode);
}

// Stop, run, calibrate and the open-loop test, the same for the PC (command register) and the PA0
// button. All modes that move need the stroke, whose write set the zero and the limits (HandleStroke);
// running also needs a stored calibration curve; nothing starts while the e-stop is active.
// Modes only start from stopped; switching directly between them stops.
// The command register always shows the actual mode.
static Result set_mode(Mode m)
{
    bool calibrated;
    Curve_IsValid(&calibrated);
    bool refused = estopActive
                || (m != MODE_STOPPED && strokeMm == 0)
                || (m == MODE_RUNNING && !calibrated)
                || (m != MODE_STOPPED && mode != MODE_STOPPED && m != mode);
    if (refused) m = MODE_STOPPED;

    Result r = RESULT(RES_OK);
    if (m != MODE_STOPPED && mode == MODE_STOPPED) {
        calTarget = 0;
        testSpeed = 0;                      // nothing moves until the PC writes a speed
        r = Result_First(r, Report_CalibrationTarget(0));
        r = Result_First(r, Report_TestSpeed(0));
    }
    Mode old = mode;
    mode = m;
    if (m == MODE_STOPPED) r = Result_First(r, Report_SpeedCommand(0));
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
    bool converted = Curve_Convert(voltage / 10000.0f, &mm).code == RES_OK;   // false: not calibrated
    bool outOfRange = converted && !(mm >= DISTANCE_MIN_MM && mm <= DISTANCE_MAX_MM);
    float linmotMm;
    LinMot_PositionMm(&linmotMm);
    int16_t speed;
    Read_SpeedCommand(&speed);
    r = Result_First(r, Recorder_Add(converted && !outOfRange ? (int16_t)lroundf(mm * 10.0f) : REC_NO_DISTANCE,
                                     voltage, (int16_t)lroundf(linmotMm * 10.0f), speed));
    if (!converted) return r;
    if (outOfRange && !isOutOfRange) rangeEvents++;     // counted once per event, not per frame
    isOutOfRange = outOfRange;
    if (outOfRange) return r;

    distanceMm = (int16_t)lroundf(mm);
    distanceTick = HAL_GetTick();
    distanceCount++;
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
    return Recorder_MarkEvent();            // a setpoint step during a recording
}

Result HandleCommand(uint16_t value)
{
    return set_mode((Mode)value);
}

Result HandleController(uint16_t value)
{
    controllerChoice = (uint8_t)value;      // read by the PID operation on every computation
    return RESULT(RES_OK);
}

// The PC writes the stroke once the drive has homed (its 0 mm): this position becomes the zero, and the
// LinMot stays inside 0 .. stroke - CAL_END_MARGIN_MM in every mode. Only while stopped (validator).
Result HandleStroke(uint16_t value)
{
    strokeMm = value;
    Result r = LinMot_SetZero();
    return Result_First(r, LinMot_SetLimits(0.0f, (float)(strokeMm - CAL_END_MARGIN_MM)));
}

Result HandleCalibrationTarget(uint16_t value)
{
    calTarget = value;
    return RESULT(RES_OK);
}

Result HandleTestSpeed(uint16_t value)
{
    testSpeed = (int16_t)value;             // used in open-loop mode only
    return Recorder_MarkEvent();            // the speed step of a recorded run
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
Result App_ControllerChoice(uint8_t *out)  { *out = controllerChoice; return RESULT(RES_OK); }
Result App_Acceleration(Acceleration *out) { *out = acceleration;     return RESULT(RES_OK); }
Result App_SensorStatus(SensorStatus *out) { *out = sensorStatus;     return RESULT(RES_OK); }
Result App_IsOutOfRange(bool *out)         { *out = isOutOfRange;     return RESULT(RES_OK); }
Result App_RangeEvents(uint16_t *out)      { *out = rangeEvents;      return RESULT(RES_OK); }
Result App_DistanceTimeouts(uint16_t *out) { *out = distanceTimeouts; return RESULT(RES_OK); }
Result App_SetpointMm(int16_t *out)        { *out = setpointMm;       return RESULT(RES_OK); }
Result App_IsRunning(bool *out)            { *out = mode == MODE_RUNNING && !estopActive; return RESULT(RES_OK); }
Result App_IsCalibrating(bool *out)        { *out = mode == MODE_CALIBRATING && !estopActive; return RESULT(RES_OK); }
Result App_CalibrationTarget(uint16_t *out) { *out = calTarget;      return RESULT(RES_OK); }
Result App_IsOpenLoop(bool *out)           { *out = mode == MODE_OPEN_LOOP && !estopActive; return RESULT(RES_OK); }
Result App_TestSpeed(int16_t *out)         { *out = testSpeed;        return RESULT(RES_OK); }

Result App_StopCalibration(void)
{
    return (mode == MODE_CALIBRATING) ? set_mode(MODE_STOPPED) : RESULT(RES_OK);
}

Result App_StopOpenLoop(void)
{
    return (mode == MODE_OPEN_LOOP) ? set_mode(MODE_STOPPED) : RESULT(RES_OK);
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

// In calibration and open-loop mode their own operations drive the LinMot, so the controllers'
// commands are ignored.
Result App_SetSpeedCommand(float speed)
{
    if (mode == MODE_CALIBRATING || mode == MODE_OPEN_LOOP) return RESULT(RES_OK);   // not a failed run
    bool on;
    App_IsRunning(&on);
    if (!on) return Result_First(Report_SpeedCommand(0), LinMot_Stop());
    if (speed >  LINMOT_MAX_SPEED_MM_S) speed =  LINMOT_MAX_SPEED_MM_S;
    if (speed < -LINMOT_MAX_SPEED_MM_S) speed = -LINMOT_MAX_SPEED_MM_S;
    return Result_First(Report_SpeedCommand((int16_t)lroundf(speed)), LinMot_SetSpeed(speed));
}
