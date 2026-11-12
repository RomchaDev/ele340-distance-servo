// E-stop as an interrupt, so it acts at once instead of after up to one operation period. CubeMX:
// PF4 as GPIO_EXTI4, falling edge, no internal pull-up, priority 0. Bouncing only re-sets the latch.

#include "stm32f3xx_hal.h"
#include "estop.h"
#include "linmot.h"

#define ESTOP_PIN GPIO_PIN_4                // PF4 = EXTI line 4

volatile bool estopActive;

// Called by the HAL for every EXTI line; signature fixed by the HAL, nobody to return to.
void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    if (pin != ESTOP_PIN) return;
    LinMot_Stop();
    estopActive = true;
}

Result Estop_Clear(void)
{
    estopActive = false;
    return RESULT(RES_OK);
}
