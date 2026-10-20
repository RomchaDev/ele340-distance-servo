// What the control node reports to the PC: values in Modbus registers that the PC reads.

#ifndef MESSAGES_H
#define MESSAGES_H

#include <stdint.h>
#include "stream_messages.h"

void Report_Distance(int16_t mm);
void Report_Deviation(int16_t mm);
void Report_State(uint8_t state);       // 0 = stopped, 1 = running, 2 = emergency stop
void Report_Command(uint16_t command);  // command changed locally (e.g. start button), so the PC reads it back
void Report_Acceleration(const Acceleration *a);

#endif
