// Handlers of the control node, called by the operation processors.

#ifndef APP_HANDLERS_H
#define APP_HANDLERS_H

#include "periodic_operation.h"
#include "stream_messages.h"

// RS-422 stream, one handler per message type
Result HandleVoltage(const StreamFrame *frame);
Result HandleAcceleration(const StreamFrame *frame);
Result HandleSensorStatus(const StreamFrame *frame);

// Modbus register operations (values already validated)
Result HandleSetpoint(uint16_t value);
Result HandleCommand(uint16_t value);
Result HandleController(uint16_t value);
Result HandleStroke(uint16_t value);
Result HandleCalibrationTarget(uint16_t value);
Result HandleTestSpeed(uint16_t value);    // open-loop test speed, signed
Result HandleCurve(uint16_t count);        // stores the curve the PC wrote

// GPIO
Result HandleStartStopButton(bool pressed);
Result HandleEstopState(bool pressed);

#define DISTANCE_TIMEOUT_MS 100u            // older distance must not drive the motor
#define SENSOR_LINK_TIMEOUT_MS 150u         // three periods of the sensor status frame
#define DISTANCE_MIN_MM 180                 // valid range of the stored calibration curve (2026-11-17: 176-1150 mm);
#define DISTANCE_MAX_MM 1150                // outside it the polynomial extrapolates

// Application state used by the controller and the health check; values through *out
Result App_DistanceMm(int16_t *out);
Result App_DistanceCount(uint16_t *out);
Result App_ControllerChoice(uint8_t *out);  // 0 = PID, 1 = PID with the predictor (register 2)    // +1 per valid distance, wraps: the PID runs once per new one
Result App_IsDistanceTimeout(bool *out);    // true before the first frame or after the timeout
Result App_DistanceTimeouts(uint16_t *out); // times the distance became older than DISTANCE_TIMEOUT_MS
Result App_Acceleration(Acceleration *out);
Result App_SensorStatus(SensorStatus *out); // last status received from the sensor node
Result App_IsOutOfRange(bool *out);        // last converted distance outside DISTANCE_MIN_MM..MAX_MM
Result App_RangeEvents(uint16_t *out);     // times the distance went out of range
Result App_IsSensorLinkLost(bool *out);     // true before the first status frame or after the timeout
Result App_SetpointMm(int16_t *out);
Result App_IsRunning(bool *out);
Result App_IsCalibrating(bool *out);
Result App_CalibrationTarget(uint16_t *out);  // [0.1 mm] from the zero
Result App_StopCalibration(void);          // e.g. when the PC link is lost
Result App_IsOpenLoop(bool *out);
Result App_TestSpeed(int16_t *out);        // [mm/s], signed, checked by the register validator
Result App_StopOpenLoop(void);             // e.g. when the PC link is lost
Result App_SetSpeedCommand(float speed);

#endif
