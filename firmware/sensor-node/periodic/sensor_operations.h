// Operations of the sensor node that measure and send data. Each sends its own message type;
// the send period is the operation's period.

#ifndef SENSOR_OPERATIONS_H
#define SENSOR_OPERATIONS_H

#include "periodic_operation.h"

PeriodicOperation MakeDistanceOperation(int id, uint32_t periodMs);       // MSG_DISTANCE
PeriodicOperation MakeAccelerationOperation(int id, uint32_t periodMs);   // MSG_ACCELERATION

// Sends the sensor node's state periodically (MSG_SENSOR_STATUS), so a lost frame is replaced
// by the next one and the control node notices if status frames stop.
PeriodicOperation MakeSensorStatusOperation(int id, uint32_t periodMs);

void Sensor_SetStatusFlag(uint8_t flag, bool on);   // SENSOR_STATUS_... bits sent by the status operation

Result ProcessDistanceOperation(PeriodicOperation *op);
Result ProcessAccelerationOperation(PeriodicOperation *op);
Result ProcessSensorStatusOperation(PeriodicOperation *op);

#endif
