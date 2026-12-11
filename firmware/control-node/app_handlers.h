// Handlers of the control node and its application state.

#ifndef APP_HANDLERS_H
#define APP_HANDLERS_H

#include "periodic_operation.h"
#include "stream_messages.h"

#define DISTANCE_TIMEOUT_MS 100u            // an older distance must not drive the motor
#define SENSOR_LINK_TIMEOUT_MS 150u         // three status frames
#define DISTANCE_MIN_MM 180                 // valid range of the calibration curve
#define DISTANCE_MAX_MM 1150
#define STROKE_DEFAULT_MM 210u              // the rig's usable stroke, for a zero taken without the PC

// RS-422 stream
Result HandleVoltage(const StreamFrame *frame);
Result HandleAcceleration(const StreamFrame *frame);
Result HandleSensorStatus(const StreamFrame *frame);

// Modbus register writes (values already validated)
Result HandleSetpoint(uint16_t value);
Result HandleCommand(uint16_t value);
Result HandleController(uint16_t value);
Result HandleStroke(uint16_t value);
Result HandleCalibrationTarget(uint16_t value);
Result HandleTestSpeed(uint16_t value);
Result HandleCurve(uint16_t count);

Result HandleEstopState(bool pressed);

// Operator panel and the health check
Result App_StartStop(void);
Result App_Stop(void);
Result App_SetZeroHere(void);               // while stopped: the drive is homed

// State for the controller and the health check
Result App_DistanceMm(int16_t *out);
Result App_DistanceCount(uint16_t *out);    // +1 per valid distance
Result App_IsDistanceTimeout(bool *out);
Result App_DistanceTimeouts(uint16_t *out);
Result App_Acceleration(Acceleration *out);
Result App_SensorStatus(SensorStatus *out);
Result App_RangeEvents(uint16_t *out);
Result App_StrokeMm(uint16_t *out);         // 0: no zero taken
Result App_IsSensorLinkLost(bool *out);
Result App_SetpointMm(int16_t *out);
Result App_IsRunning(bool *out);
Result App_IsCalibrating(bool *out);
Result App_CalibrationTarget(uint16_t *out);  // [0.1 mm]
Result App_StopCalibration(void);
Result App_IsOpenLoop(bool *out);
Result App_TestSpeed(int16_t *out);         // [mm/s]
Result App_StopOpenLoop(void);
Result App_SetSpeedCommand(float speed);

#endif
