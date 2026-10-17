// Emergency stop of the control node: SW1 on ELE340_GRSN, pin PF4 (pressed = LOW).

#ifndef ESTOP_H
#define ESTOP_H

#include <stdbool.h>

extern volatile bool estopActive;           // latched; set by the e-stop interrupt

void Estop_Clear(void);                     // only when SW1 is released, see HandleEstopState

#endif
