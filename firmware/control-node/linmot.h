// LinMot drive: step pulses on PB4 (TIM3_CH1), direction on PB5. The drive (LinMot Talk: Step/Dir
// on X13, Position Indexing) moves one increment per rising edge, so the pulse frequency sets the speed.
// TIM2 counts the pulses (clocked by TIM3), so the position is known exactly; positive = forward.

#ifndef LINMOT_H
#define LINMOT_H

#include <stdbool.h>
#include "result.h"

// TARGET_RIG_BUILD: the firmware for the second rig that moves the target in P4 (its drive is set to 1 um per pulse
// and its direction input is inverted). Not defined in the servo's own build.
#ifdef TARGET_RIG_BUILD
#define LINMOT_UM_PER_PULSE   1.0f          // the target rig's drive: 1 um per pulse
#define LINMOT_MAX_SPEED_MM_S 200.0f        // 200 kHz at 1 um, below the MAX3084's 250 kHz
#else
#define LINMOT_UM_PER_PULSE   5.0f          // must match "Pos. Indexing Settings, Resolution" in LinMot Talk
#define LINMOT_MAX_SPEED_MM_S 500.0f        // 100 kHz; the MAX3084 on the card carries up to 250 kHz (1.25 m/s at 5 um);
                                            // the drive's own VA limit (LinMot Talk) must be above this
#endif
#define LINMOT_MAX_ACCEL_MM_S2 5000.0f      // below the drive's VA acceleration (10 m/s^2); braking from full speed: 25 mm

Result LinMot_Init(void);                   // after MX_TIM3_Init: output off, pulse counter on, position 0
Result LinMot_Start(void);                  // allow pulses again after LinMot_Stop
Result LinMot_SetSpeed(float speedMmS);     // main context; signed, ramped to LINMOT_MAX_ACCEL_MM_S2, braked before the limits
Result LinMot_Update(void);                 // main context, every pass: ramps and brakes towards the last speed set
Result LinMot_Stop(void);                   // also from an interrupt: pulses off until LinMot_Start

// Main context only.
Result LinMot_PositionMm(float *mm);        // relative to the zero
Result LinMot_SetZero(void);                // while standing: here is 0; clears the limits (they belonged to the old zero)
Result LinMot_SetLimits(float minMm, float maxMm);  // RES_ERR_KIND if min >= max

#endif
