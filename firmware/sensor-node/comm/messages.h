// What the sensor node reports to the control node, over the RS-422 stream.
// Each function returns false if the frame could not be queued.

#ifndef MESSAGES_H
#define MESSAGES_H

#include <stdbool.h>
#include "stream_messages.h"

bool Report_Distance(int16_t mm);
bool Report_Acceleration(const Acceleration *a);
bool Report_SensorStatus(uint8_t code);

#endif
