// What the control node reports to the PC: values in Modbus registers that the PC reads,
// and the calibration curve the PC writes.

#ifndef MESSAGES_H
#define MESSAGES_H

#include <stdint.h>
#include "result.h"
#include "stream_messages.h"
#include "curve.h"

Result Report_Distance(int16_t mm);
Result Report_Deviation(int16_t mm);
Result Report_State(uint8_t state);         // 0 = stopped, 1 = running, 2 = emergency stop
Result Report_Command(uint16_t command);    // command changed locally (e.g. start button), so the PC reads it back
Result Report_Acceleration(const Acceleration *a);
Result Report_Voltage(uint16_t tenthMv, uint16_t sampleCount);
Result Report_LinMotPosition(int16_t tenthMm);
Result Report_CalibrationTarget(uint16_t tenthMm);  // reset when calibration starts
Result Report_TestSpeed(int16_t mmS);       // reset when the open-loop test starts
Result Report_SpeedCommand(int16_t mmS);    // speed commanded to the LinMot
Result Read_SpeedCommand(int16_t *mmS);     // the last reported one, for the recorder
Result Report_Curve(const Curve *c);       // the curve in use, so the PC can read it back
Result Read_Curve(uint16_t count, Curve *out);     // the curve the PC wrote into the registers

typedef struct { float kp, ti, td, tf, sigmaA; } PidGains;   // as written by the PC, not checked
Result Read_PidGains(PidGains *out);

#endif
