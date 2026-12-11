#include <math.h>
#include "app_handlers.h"
#include "messages.h"
#include "estop.h"
#include "linmot.h"
#include "curve.h"
#include "calibration.h"
#include "recorder.h"
#include "controller.h"
#include "errors.h"

typedef enum { MODE_STOPPED = 0, MODE_RUNNING = 1, MODE_CALIBRATING = 3, MODE_OPEN_LOOP = 4 } Mode;   // = commands

static uint16_t voltage;                    // [0.1 mV]
static uint16_t sampleCount;
static bool isOutOfRange;                   // either side, for counting the events
static uint16_t rangeEvents;
static int16_t distanceMm;
static uint16_t distanceCount;
static uint32_t distanceTick;
static bool isStartup = true;               // no distance yet
static bool isTimeout = true;               // each timeout is counted once, none before the first frame
static uint16_t distanceTimeouts;
static Acceleration acceleration;
static SensorStatus sensorStatus;
static uint32_t statusTick;
static bool isStatusStartup = true;
static int16_t setpointMm = 500;            // = the default of REG_SETPOINT
static Mode mode;
static uint16_t strokeMm;                   // 0: no zero taken yet
static uint16_t calTarget;                  // [0.1 mm]
static int16_t testSpeed;                   // [mm/s]

static Result update_state(void)
{
    return Report_State(estopActive ? 2 : (uint8_t)mode);
}

// Every mode except stop needs a zero and the sensor link; running also needs a curve; nothing starts
// during the e-stop (errors.h: ERR_BLOCKING). A mode starts only from stopped; a switch between modes stops.
static Result set_mode(Mode m)
{
    bool calibrated, linkLost;
    Curve_IsValid(&calibrated);
    App_IsSensorLinkLost(&linkLost);
    bool refused = estopActive
                || (m != MODE_STOPPED && (strokeMm == 0 || linkLost))
                || (m == MODE_RUNNING && !calibrated)
                || (m != MODE_STOPPED && mode != MODE_STOPPED && m != mode);
    if (refused) m = MODE_STOPPED;

    Result r = RESULT(RES_OK);
    if (m != MODE_STOPPED && mode == MODE_STOPPED) {
        calTarget = 0;
        testSpeed = 0;
        r = Result_First(r, Errors_Set(ERR_DRIVE, false));     // judged again from this start
        r = Result_First(r, Report_CalibrationTarget(0));
        r = Result_First(r, Report_TestSpeed(0));
    }
    Mode old = mode;
    mode = m;
    if (m == MODE_STOPPED) {
        r = Result_First(r, Report_SpeedCommand(0));
        r = Result_First(r, LinMot_Stop());
    } else if (old == MODE_STOPPED) {
        r = Result_First(r, LinMot_Start());    // not again: it resets the ramp
    }
    r = Result_First(r, Report_Command((uint16_t)m));
    return Result_First(r, update_state());
}

// The position becomes the zero; the LinMot stays inside 0 .. stroke - margin in every mode.
static Result set_zero(uint16_t stroke)
{
    strokeMm = stroke;
    Result r = LinMot_SetZero();
    r = Result_First(r, LinMot_SetLimits(0.0f, (float)(strokeMm - CAL_END_MARGIN_MM)));
    return Result_First(r, Report_Stroke(strokeMm));
}

// ---------------------------------------------------------------- RS-422 stream

// Every voltage goes to the PC (calibration); a distance needs a curve and the valid range.
Result HandleVoltage(const StreamFrame *frame)
{
    Result r = Decode_Voltage(frame, &voltage);
    if (r.code != RES_OK) return r;
    sampleCount++;
    r = Report_Voltage(voltage, sampleCount);

    float mm, linmotMm;
    bool converted = Curve_Convert(voltage / 10000.0f, &mm).code == RES_OK;
    bool outOfRange = converted && !(mm >= DISTANCE_MIN_MM && mm <= DISTANCE_MAX_MM);
    LinMot_PositionMm(&linmotMm);
    int16_t speed;
    Read_SpeedCommand(&speed);
    r = Result_First(r, Recorder_Add(converted && !outOfRange ? (int16_t)lroundf(mm * 10.0f) : REC_NO_DISTANCE,
                                     voltage, (int16_t)lroundf(linmotMm * 10.0f), speed));
    r = Result_First(r, Errors_Set(ERR_TOO_CLOSE, converted && mm < DISTANCE_MIN_MM));
    r = Result_First(r, Errors_Set(ERR_TOO_FAR, converted && mm > DISTANCE_MAX_MM));
    if (!converted) return r;
    if (outOfRange && !isOutOfRange) rangeEvents++;
    isOutOfRange = outOfRange;
    if (outOfRange) return r;

    distanceMm = (int16_t)lroundf(mm);
    distanceTick = HAL_GetTick();
    distanceCount++;
    isStartup = false;
    r = Result_First(r, Report_Distance(distanceMm));
    return Result_First(r, Report_Deviation((int16_t)(distanceMm - setpointMm)));
}

Result HandleAcceleration(const StreamFrame *frame)
{
    Result r = Decode_Acceleration(frame, &acceleration);
    if (r.code != RES_OK) return r;
    return Report_Acceleration(&acceleration);
}

Result HandleSensorStatus(const StreamFrame *frame)
{
    Result r = Decode_SensorStatus(frame, &sensorStatus);
    if (r.code != RES_OK) return r;
    statusTick = HAL_GetTick();
    isStatusStartup = false;
    return RESULT(RES_OK);
}

// ---------------------------------------------------------------- Modbus register writes

Result HandleSetpoint(uint16_t value)
{
    setpointMm = (int16_t)value;
    return Recorder_MarkEvent();
}

Result HandleCommand(uint16_t value)
{
    return set_mode((Mode)value);
}

Result HandleController(uint16_t value)
{
    return Controller_Select((uint8_t)value);
}

Result HandleStroke(uint16_t value)         // after homing the drive; only while stopped (validator)
{
    return set_zero(value);
}

Result HandleCalibrationTarget(uint16_t value)
{
    calTarget = value;
    return RESULT(RES_OK);
}

Result HandleTestSpeed(uint16_t value)
{
    testSpeed = (int16_t)value;
    return Recorder_MarkEvent();
}

// Stores the curve the PC wrote, only while stopped (the flash write blocks the CPU). The registers
// then show the curve in use, also after a refused or invalid one.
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

// The stop itself is the e-stop interrupt (estop.c). This stops the mode, so the servo does not
// restart by itself, and clears the latch once SW1 is released.
Result HandleEstopState(bool pressed)
{
    Result r = Errors_Set(ERR_ESTOP, estopActive);
    if (estopActive && mode != MODE_STOPPED) r = set_mode(MODE_STOPPED);
    if (estopActive && !pressed) r = Result_First(r, Estop_Clear());
    return Result_First(r, update_state());
}

// ---------------------------------------------------------------- operator panel

Result App_StartStop(void)
{
    return set_mode(mode == MODE_STOPPED ? MODE_RUNNING : MODE_STOPPED);
}

Result App_Stop(void)
{
    return set_mode(MODE_STOPPED);
}

Result App_SetZeroHere(void)
{
    if (mode != MODE_STOPPED) return RESULT(RES_DISABLED);
    return set_zero(strokeMm ? strokeMm : STROKE_DEFAULT_MM);
}

// ---------------------------------------------------------------- state

Result App_DistanceMm(int16_t *out)        { *out = distanceMm;       return RESULT(RES_OK); }
Result App_DistanceCount(uint16_t *out)    { *out = distanceCount;    return RESULT(RES_OK); }
Result App_Acceleration(Acceleration *out) { *out = acceleration;     return RESULT(RES_OK); }
Result App_SensorStatus(SensorStatus *out) { *out = sensorStatus;     return RESULT(RES_OK); }
Result App_StrokeMm(uint16_t *out)         { *out = strokeMm;         return RESULT(RES_OK); }
Result App_RangeEvents(uint16_t *out)      { *out = rangeEvents;      return RESULT(RES_OK); }
Result App_DistanceTimeouts(uint16_t *out) { *out = distanceTimeouts; return RESULT(RES_OK); }
Result App_SetpointMm(int16_t *out)        { *out = setpointMm;       return RESULT(RES_OK); }
Result App_IsRunning(bool *out)            { *out = mode == MODE_RUNNING && !estopActive;     return RESULT(RES_OK); }
Result App_IsCalibrating(bool *out)        { *out = mode == MODE_CALIBRATING && !estopActive; return RESULT(RES_OK); }
Result App_IsOpenLoop(bool *out)           { *out = mode == MODE_OPEN_LOOP && !estopActive;   return RESULT(RES_OK); }
Result App_CalibrationTarget(uint16_t *out) { *out = calTarget;       return RESULT(RES_OK); }
Result App_TestSpeed(int16_t *out)         { *out = testSpeed;        return RESULT(RES_OK); }

Result App_StopCalibration(void)
{
    return (mode == MODE_CALIBRATING) ? set_mode(MODE_STOPPED) : RESULT(RES_OK);
}

Result App_StopOpenLoop(void)
{
    return (mode == MODE_OPEN_LOOP) ? set_mode(MODE_STOPPED) : RESULT(RES_OK);
}

Result App_IsSensorLinkLost(bool *out)
{
    *out = isStatusStartup || HAL_GetTick() - statusTick > SENSOR_LINK_TIMEOUT_MS;
    return RESULT(RES_OK);
}

Result App_IsDistanceTimeout(bool *out)
{
    bool timeout = isStartup || HAL_GetTick() - distanceTick > DISTANCE_TIMEOUT_MS;   // unsigned: wraps correctly
    if (timeout && !isTimeout) distanceTimeouts++;
    isTimeout = timeout;
    *out = timeout;
    return RESULT(RES_OK);
}

// Calibration and the open-loop test drive the LinMot themselves.
Result App_SetSpeedCommand(float speed)
{
    if (mode == MODE_CALIBRATING || mode == MODE_OPEN_LOOP) return RESULT(RES_OK);
    bool on;
    App_IsRunning(&on);
    if (!on) return Result_First(Report_SpeedCommand(0), LinMot_Stop());
    if (speed >  LINMOT_MAX_SPEED_MM_S) speed =  LINMOT_MAX_SPEED_MM_S;
    if (speed < -LINMOT_MAX_SPEED_MM_S) speed = -LINMOT_MAX_SPEED_MM_S;
    return Result_First(Report_SpeedCommand((int16_t)lroundf(speed)), LinMot_SetSpeed(speed));
}
