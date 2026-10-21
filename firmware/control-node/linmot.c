#include <math.h>
#include "stm32f3xx_hal.h"
#include "linmot.h"

// CubeMX: TIM3 CH1 on PB4
extern TIM_HandleTypeDef htim3;

#define DIR_PORT GPIOB
#define DIR_PIN  GPIO_PIN_5

static volatile bool stopped = true;        // set by LinMot_Stop, cleared by LinMot_Start
static bool pulsing;
static bool forward;
static float speed;                         // current speed [mm/s]
static uint32_t lastTick;

static uint32_t timer_clock(void)           // APB1 timers run at 2 x PCLK1 if APB1 is divided
{
    uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();

    // APB1 prescaler == 1 => timer freq = APB1 freq = 72MHz, otherwise it is APB1 freq * 2
    return ((RCC->CFGR & RCC_CFGR_PPRE1) == RCC_CFGR_PPRE1_DIV1) ? pclk1 : 2u * pclk1;
}

static void output_off(void)                // pulse output held low, counter stopped
{
    TIM_TypeDef *t = htim3.Instance;
    t->CR1 &= ~TIM_CR1_CEN;
    t->CCMR1 = (t->CCMR1 & ~TIM_CCMR1_OC1M) | TIM_OCMODE_FORCED_INACTIVE;
    pulsing = false;
}

static void output_on(void)                 // start toggling from a fresh period
{
    TIM_TypeDef *t = htim3.Instance;
    t->CNT = 0;
    t->EGR = TIM_EGR_UG;                    // counter stopped, so no update would come: load PSC/ARR now
    t->CCMR1 = (t->CCMR1 & ~TIM_CCMR1_OC1M) | TIM_OCMODE_TOGGLE;
    t->CR1 |= TIM_CR1_CEN;
    pulsing = true;
}

// Toggle mode: one output period = two timer periods, so f_out = f_tim / (2 (PSC+1)(ARR+1)).
static void set_frequency(float hz)
{
    TIM_TypeDef *t = htim3.Instance;
    uint32_t ticks = (uint32_t)(timer_clock() / (2.0f * hz));
    uint32_t psc = ticks / 65536u;         // smallest prescaler that keeps ARR within 16 bits
    t->PSC = psc;
    t->ARR = ticks / (psc + 1u) - 1u;
    if (!pulsing) output_on();
}

void LinMot_Init(void)
{
    // set_frequency relies on both while the timer runs, so they are not left to CubeMX
    htim3.Instance->CR1 |= TIM_CR1_ARPE;    // new ARR only at the next update: running period not cut or stretched
    htim3.Instance->CCR1 = 0;               // toggle needs CCR1 <= ARR for every frequency
    HAL_TIM_OC_Start(&htim3, TIM_CHANNEL_1);
    output_off();
    stopped = true;
}

void LinMot_Start(void)
{
    speed = 0.0f;
    lastTick = HAL_GetTick();
    stopped = false;
}

void LinMot_Stop(void)
{
    stopped = true;
    output_off();
}

void LinMot_SetSpeed(float target)
{
    uint32_t now = HAL_GetTick();
    float dt = (now - lastTick) / 1000.0f;
    lastTick = now;
    if (dt > 0.1f) dt = 0.1f;               // first call or long pause: no jump

    if (target >  LINMOT_MAX_SPEED_MM_S) target =  LINMOT_MAX_SPEED_MM_S;
    if (target < -LINMOT_MAX_SPEED_MM_S) target = -LINMOT_MAX_SPEED_MM_S;
    float step = LINMOT_MAX_ACCEL_MM_S2 * dt;
    float delta = target - speed;
    speed += (delta > step) ? step : (delta < -step) ? -step : delta;

    float hz = fabsf(speed) * 1000.0f / LINMOT_UM_PER_PULSE;

    // Interrupts off so an e-stop cannot fall between the check and the register writes.
    __disable_irq();
    if (stopped || hz < 1.0f) {
        output_off();
    } else {
        bool fwd = speed > 0.0f;
        if (fwd != forward) {               // direction changes only while no pulses are output
            output_off();
            HAL_GPIO_WritePin(DIR_PORT, DIR_PIN, fwd ? GPIO_PIN_SET : GPIO_PIN_RESET);   // TODO: which level is which direction (test)
            forward = fwd;
        }
        set_frequency(hz);
    }
    __enable_irq();
}
