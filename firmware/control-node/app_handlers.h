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

// Application state used by the controller
int16_t App_DistanceMm(void);
Acceleration App_Acceleration(void);
int16_t App_SetpointMm(void);
bool App_IsRunning(void);
void App_SetSpeedCommand(float speed);

#endif
