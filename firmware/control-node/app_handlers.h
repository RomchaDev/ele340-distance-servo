// Handlers of the control node, called by the operation processors.

#ifndef APP_HANDLERS_H
#define APP_HANDLERS_H

#include "periodic_operation.h"
#include "stream_messages.h"

// RS-422 stream, one handler per message type
void HandleDistance(const StreamFrame *frame);
void HandleAcceleration(const StreamFrame *frame);
void HandleSensorStatus(const StreamFrame *frame);

// Modbus register operations (values already validated)
void HandleSetpoint(uint16_t value);
void HandleCommand(uint16_t value);
void HandleController(uint16_t value);

// GPIO
void HandleStartStopButton(bool pressed);
void HandleEstopState(bool pressed);

#define DISTANCE_TIMEOUT_MS 100u            // older distance must not drive the motor

// Application state used by the controller and the health check
int16_t App_DistanceMm(void);
bool App_IsDistanceTimeout(void);           // true before the first frame or after the timeout
uint16_t App_DistanceTimeouts(void);        // times the distance became older than DISTANCE_TIMEOUT_MS
Acceleration App_Acceleration(void);
SensorStatus App_SensorStatus(void);        // last status received from the sensor node
int16_t App_SetpointMm(void);
bool App_IsRunning(void);
void App_SetSpeedCommand(float speed);

#endif
