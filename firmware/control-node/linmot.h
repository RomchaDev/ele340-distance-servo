// LinMot drive: step pulses on PB4 (TIM3_CH1), direction on PB5. The drive (LinMot Talk: Step/Dir
// on X13, Position Indexing) moves one increment per rising edge, so the pulse frequency sets the speed.
// TIM2 counts the pulses (clocked by TIM3), so the position is known exactly; positive = forward.

#ifndef LINMOT_H
#define LINMOT_H

#include <stdbool.h>
#include "result.h"

#define LINMOT_UM_PER_PULSE   1.0f          // must match "Pos. Indexing Settings, Resolution" in LinMot Talk
#define LINMOT_MAX_SPEED_MM_S 200.0f        // MAX3084 on the card: max 500 kbps = 250 kHz = 250 mm/s at 1 um
#define LINMOT_MAX_ACCEL_MM_S2 2000.0f      // TODO: from the moving mass and the control design

Result LinMot_Init(void);                   // after MX_TIM3_Init: output off, pulse counter on, position 0
Result LinMot_Start(void);                  // allow pulses again after LinMot_Stop
Result LinMot_SetSpeed(float speedMmS);     // main context; signed, ramped to LINMOT_MAX_ACCEL_MM_S2, braked before the limits
Result LinMot_Stop(void);                   // also from an interrupt: pulses off until LinMot_Start

// Main context only.
Result LinMot_PositionMm(float *mm);        // relative to the zero
Result LinMot_SetZero(void);                // while standing: here is 0; clears the limits (they belonged to the old zero)
Result LinMot_SetLimits(float minMm, float maxMm);  // RES_ERR_KIND if min >= max

#endif
