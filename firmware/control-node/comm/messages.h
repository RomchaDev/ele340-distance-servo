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
Result Report_State(uint8_t state);         // 0 stopped, 1 running, 2 e-stop, 3 calibrating, 4 open loop
Result Report_Command(uint16_t command);    // a mode changed locally (button, e-stop)
Result Report_Controller(uint8_t id);       // a controller selected locally (button)
Result Report_Stroke(uint16_t mm);          // a zero taken locally (button)
Result Report_Acceleration(const Acceleration *a);
Result Report_Voltage(uint16_t tenthMv, uint16_t sampleCount);
Result Report_LinMotPosition(int16_t tenthMm);
Result Report_CalibrationTarget(uint16_t tenthMm);  // reset when calibration starts
Result Report_TestSpeed(int16_t mmS);       // reset when the open-loop test starts
Result Report_SpeedCommand(int16_t mmS);    // speed commanded to the LinMot
Result Read_SpeedCommand(int16_t *mmS);     // the last reported one, for the recorder
Result Report_Curve(const Curve *c);       // the curve in use, so the PC can read it back
Result Read_Curve(uint16_t count, Curve *out);     // the curve the PC wrote into the registers

typedef struct { float kp, ti, td, tf, sigmaA; } PidGains;   // not checked: the controller clamps them

#define SETUP_USED   0x1u                   // in the list; 0 = deleted
#define SETUP_KALMAN 0x2u                   // on the Kalman estimate; without: on the reading low-passed by Tf
#define SETUP_SMITH  0x4u                   // the own travel the reading does not show yet is taken out
#define SETUP_FLAGS  0x7u
typedef struct { uint16_t flags, pad; PidGains gains; } ControllerSetup;
Result Read_Setup(uint8_t id, ControllerSetup *out);           // id 1..CTRL_SLOTS
Result Report_Setup(uint8_t id, const ControllerSetup *s);

#endif
