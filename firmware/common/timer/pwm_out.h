// 50 % square wave on channel 1 of a timer: PWM mode 1, frequency set at run time.
// CubeMX: the timer's channel 1 in PWM generation mode on its output pin.

#ifndef PWM_OUT_H
#define PWM_OUT_H

#include <stdbool.h>
#include "stm32f3xx_hal.h"
#include "result.h"

typedef struct {
    TIM_HandleTypeDef *htim;
    volatile bool running;          // also changed from interrupts (e-stop)
} PwmOut;

Result PwmOut_Init(PwmOut *p, TIM_HandleTypeDef *htim);  // after MX_TIMx_Init: output low, counter stopped
Result PwmOut_SetFrequency(PwmOut *p, float hz);         // while running: takes effect at the next period
Result PwmOut_Start(PwmOut *p);                           // from a fresh period; no effect if running
Result PwmOut_Stop(PwmOut *p);                            // output low at once; also from an interrupt

#endif
