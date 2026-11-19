// Recorder: stores one sample per voltage frame (10 ms) with the control node's own 1 ms tick, so
// the PC can measure responses without USB and Windows latency. The PC starts and stops it and reads
// the samples through a window of registers while it runs (communication.md, registers 64-187); the
// ring holds the last REC_CAPACITY samples, so a recording can be as long as the PC keeps reading.

#ifndef RECORDER_H
#define RECORDER_H

#include <stdint.h>
#include "result.h"

#define REC_CAPACITY        800u            // ring of samples: the last 8 s at 10 ms, 8 KB of RAM
#define REC_VALUES          5u              // per sample: time, distance, voltage, LinMot position, speed command
#define REC_WINDOW_SAMPLES  24u             // per readout: 120 registers, below the Modbus limit of 125
#define REC_NO_DISTANCE     INT16_MIN       // no curve, or the distance outside the valid range
#define REC_NO_EVENT        0xFFFFu
#define REC_NO_SAMPLE       0xFFFFu         // time of a window sample that is not (or no longer) available

Result Recorder_Add(int16_t distanceTenthMm, uint16_t voltageTenthMv,
                    int16_t linmotTenthMm, int16_t speedMmS);   // from HandleVoltage; ignored when not recording
Result Recorder_MarkEvent(void);            // the PC changed the test speed or the setpoint

// Modbus register operations (values already validated)
Result HandleRecControl(uint16_t value);    // 1 = start (clears), 0 = stop
Result HandleRecIndex(uint16_t value);      // fills the readout window from this sample number on

#endif
