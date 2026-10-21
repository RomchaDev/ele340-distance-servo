#include <math.h>
#include "stm32f3xx_hal.h"
#include "linmot.h"
#include "pwm_out.h"

// CubeMX: TIM3 CH1 on PB4
extern TIM_HandleTypeDef htim3;

#define DIR_PORT GPIOB
#define DIR_PIN  GPIO_PIN_5

static PwmOut pulses;
static volatile bool stopped = true;        // set by LinMot_Stop, cleared by LinMot_Start
static bool forward;
static float speed;                         // current speed [mm/s]
static uint32_t lastTick;

void LinMot_Init(void)
{
    PwmOut_Init(&pulses, &htim3);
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
    PwmOut_Stop(&pulses);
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
        PwmOut_Stop(&pulses);
    } else {
        bool fwd = speed > 0.0f;
        if (fwd != forward) {               // direction changes only while no pulses are output
            PwmOut_Stop(&pulses);
            HAL_GPIO_WritePin(DIR_PORT, DIR_PIN, fwd ? GPIO_PIN_SET : GPIO_PIN_RESET);   // TODO: which level is which direction (test)
            forward = fwd;
        }
        PwmOut_SetFrequency(&pulses, hz);
        PwmOut_Start(&pulses);              // no effect while already pulsing
    }
    __enable_irq();
}
