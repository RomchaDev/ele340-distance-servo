// PID controller: distance -> speed command, once per new distance (every 10 ms frame).
// Gains from the Modbus registers 52-59 (Kp, Ti, Td, Tf), so the PC can change them while running.

#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include "result.h"

#define PID_PERIOD_MS 1u                    // checks for a new distance; computes only when one arrived
#define PID_TS_S      0.010f                // sample time: one distance frame every 10 ms

Result HandlePidController(void);           // task operation

#endif
