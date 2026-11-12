// What the sensor node reports to the control node, over the RS-422 stream.
// Each function returns RES_ERR_SEND if the frame could not be queued.

#ifndef MESSAGES_H
#define MESSAGES_H

#include "result.h"
#include "stream_messages.h"

Result Report_Voltage(uint16_t tenthMv);
Result Report_Acceleration(const Acceleration *a);
Result Report_SensorStatus(const SensorStatus *s);

#endif
