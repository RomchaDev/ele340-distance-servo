// Discrete PID shared by all controller variants: only the arithmetic. It knows nothing about
// registers, the LinMot, timeouts or filters; the controller around it decides where y comes from.
// Pure C without HAL, so it also runs in the host test (firmware/host-tests).
// Algorithm: control design plan 3.4, lecture 10-28, with e = y - r (distance - setpoint).

#ifndef PID_CORE_H
#define PID_CORE_H

#include <stdbool.h>

#define PID_TS_S 0.010f                     // sample time: one new distance every 10 ms

typedef struct {
    float kp;                               // [1/s] = (mm/s) per mm
    float ti;                               // [s]; 0 = no integral action
    float td;                               // [s]; 0 = no derivative action
    float tf;                               // [s]; time constant of the measurement filter for the D term
    float b;                                // setpoint weight 0..1; 1 = no setpoint filter
    float uMax;                             // output limit [mm/s]
} PidParams;

typedef struct {
    float ui_1, e_1, ymf_1, rx_1;           // values of the previous sample
    bool reset;                             // true: the next sample starts without a jump (bumpless)
} PidState;

void  Pid_Reset(PidState *s);               // call when stopped; also correct for a zeroed struct
void  Pid_Sanitise(PidParams *p);           // NaN or negative -> 0, b limited to 0..1 (NaN b -> 1)
float Pid_Compute(PidState *s, const PidParams *p, float y, float r);   // speed command [mm/s]

#endif
