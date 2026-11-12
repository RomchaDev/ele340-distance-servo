#include "pwm_out.h"

static uint32_t timer_clock(void)           // clock of the APB1 timers [Hz]
{
    uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();

    bool divided = (RCC->CFGR & RCC_CFGR_PPRE1) != RCC_CFGR_PPRE1_DIV1;
    return divided ? 2u * pclk1 : pclk1;    // 2 x PCLK1 if APB1 is divided
}

Result PwmOut_Init(PwmOut *p, TIM_HandleTypeDef *htim)
{
    p->htim = htim;
    TIM_TypeDef *t = htim->Instance;

    // New PSC, ARR and CCR1 wait for the next period,
    // so a running period is never affected.
    // Set here and not left to CubeMX: PwmOut_SetFrequency relies on both.
    t->CR1 |= TIM_CR1_ARPE;
    t->CCMR1 |= TIM_CCMR1_OC1PE;

    // channel output on (CCER)
    if (HAL_TIM_PWM_Start(htim, TIM_CHANNEL_1) != HAL_OK) return RESULT(RES_ERR_HW);
    return PwmOut_Stop(p);
}

// f_pin = f_tim / ((PSC + 1) (ARR + 1)), duty = CCR1 / (ARR + 1)
Result PwmOut_SetFrequency(PwmOut *p, float hz)
{
    TIM_TypeDef *t = p->htim->Instance;
    uint32_t ticks = (uint32_t)(timer_clock() / hz + 0.5f); // + 0.5 rounds the result
    uint32_t psc = (ticks - 1u) / 65536u;  // smallest PSC that keeps ARR in 16 bits
    uint32_t arr = ticks / (psc + 1u) - 1u; // counter runs 0..ARR, so ARR = counts - 1
    t->PSC = psc;
    t->ARR = arr;
    t->CCR1 = (arr + 1u) / 2u;              // 50 %
    return RESULT(RES_OK);
}

Result PwmOut_Start(PwmOut *p)
{
    if (p->running) return RESULT(RES_OK);
    TIM_TypeDef *t = p->htim->Instance;
    t->EGR = TIM_EGR_UG;    // counter stopped: load PSC, ARR, CCR1 now, count from 0
    t->CCMR1 = (t->CCMR1 & ~TIM_CCMR1_OC1M) | TIM_OCMODE_PWM1;
    t->CR1 |= TIM_CR1_CEN;
    p->running = true;
    return RESULT(RES_OK);
}

Result PwmOut_Stop(PwmOut *p)
{
    if (p->htim == NULL) return RESULT(RES_DISABLED);   // not initialised (test builds)
    TIM_TypeDef *t = p->htim->Instance;
    t->CR1 &= ~TIM_CR1_CEN;
    t->CCMR1 = (t->CCMR1 & ~TIM_CCMR1_OC1M) | TIM_OCMODE_FORCED_INACTIVE;
    p->running = false;
    return RESULT(RES_OK);
}
