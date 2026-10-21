// 50 % square wave on channel 1 of a timer: PWM mode 1, frequency set at run time.
// CubeMX: the timer's channel 1 in PWM generation mode on its output pin.

#ifndef PWM_OUT_H
#define PWM_OUT_H

#include <stdbool.h>
#include "stm32f3xx_hal.h"

typedef struct {
    TIM_HandleTypeDef *htim;
    volatile bool running;          // also changed from interrupts (e-stop)
} PwmOut;

bool PwmOut_Init(PwmOut *p, TIM_HandleTypeDef *htim);  // after MX_TIMx_Init: output low, counter stopped
void PwmOut_SetFrequency(PwmOut *p, float hz);         // while running: takes effect at the next period
void PwmOut_Start(PwmOut *p);                           // from a fresh period; no effect if running
void PwmOut_Stop(PwmOut *p);                            // output low at once; also from an interrupt

#endif
