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
static float target;                        // last commanded speed [mm/s]
static uint32_t lastTick;

static int32_t position;                    // [pulses] from the zero
static uint32_t lastCount;                  // TIM2 count at the last update of position
static bool limited;                        // limits set since the last zero
static float minMm, maxMm;

// Every pulse starts with an update event of TIM3 (overflow, or the UG in PwmOut_Start),
// which clocks TIM2 through the internal trigger ITR2.
// Set here and not in CubeMX: only this file uses TIM2.
static Result start_counter(void)
{
    __HAL_RCC_TIM2_CLK_ENABLE();
    TIM3->CR2 = (TIM3->CR2 & ~TIM_CR2_MMS) | TIM_TRGO_UPDATE;
    TIM2->ARR = 0xFFFFFFFFu;                // 32 bit, wraps
    TIM2->SMCR = TIM_TS_ITR2 | TIM_SLAVEMODE_EXTERNAL1;
    TIM2->CR1 = TIM_CR1_CEN;

    // Check the trigger connection: one update of TIM3 while its output is forced low (no pulse).
    uint32_t before = TIM2->CNT;
    TIM3->EGR = TIM_EGR_UG;
    for (uint32_t i = 0; i < 100u && TIM2->CNT == before; i++) {}
    if (TIM2->CNT - before != 1u) return RESULT(RES_ERR_HW);
    lastCount = TIM2->CNT;
    position = 0;
    return RESULT(RES_OK);
}

// The direction only changes while no pulses are output, so all new pulses went one way.
static void update_position(void)
{
    uint32_t count = TIM2->CNT;
    uint32_t n = count - lastCount;         // unsigned: correct across the wrap
    lastCount = count;
    position += forward ? (int32_t)n : -(int32_t)n;
}

// DIR low = the drive's positive direction, away from its homing stop (tested on the rig, 2026-11-12).
static void set_direction(bool fwd)
{
#ifdef TARGET_RIG_BUILD
    HAL_GPIO_WritePin(DIR_PORT, DIR_PIN, fwd ? GPIO_PIN_SET : GPIO_PIN_RESET);   // the target rig's drive: inverted
#else
    HAL_GPIO_WritePin(DIR_PORT, DIR_PIN, fwd ? GPIO_PIN_RESET : GPIO_PIN_SET);
#endif
    forward = fwd;
}

// Caps the speed towards a limit so that the ramp can still stop there:
// v <= sqrt(2 a d), with d shortened by the travel until the next call (|v| dt).
static float brake_for_limits(float v, float dt)
{
    if (!limited || v == 0.0f) return v;
    float mm = position * (LINMOT_UM_PER_PULSE / 1000.0f);
    float d = (v > 0.0f) ? maxMm - mm : mm - minMm;   // distance to the limit ahead
    d -= fabsf(speed) * dt;
    if (d <= 0.0f) return 0.0f;
    float vMax = sqrtf(2.0f * LINMOT_MAX_ACCEL_MM_S2 * d);
    if (v >  vMax) return  vMax;
    if (v < -vMax) return -vMax;
    return v;
}

Result LinMot_Init(void)
{
    stopped = true;
    limited = false;
    set_direction(false);                   // the pin matches `forward` from the start
    Result r = PwmOut_Init(&pulses, &htim3);    // first: the counter check needs TIM3 stopped, output low
    return Result_First(r, start_counter());
}

Result LinMot_Start(void)
{
    speed = 0.0f;
    target = 0.0f;
    lastTick = HAL_GetTick();
    stopped = false;
    return RESULT(RES_OK);
}

Result LinMot_Stop(void)
{
    stopped = true;
    return PwmOut_Stop(&pulses);
}

Result LinMot_SetSpeed(float speedMmS)
{
    target = speedMmS;
    return LinMot_Update();
}

// Every pass, not only on a new command: the pulses run on between the controller's commands
// (up to the distance timeout), and the limits must still brake them.
Result LinMot_Update(void)
{
    uint32_t now = HAL_GetTick();
    float dt = (now - lastTick) / 1000.0f;
    lastTick = now;
    if (dt > 0.1f) dt = 0.1f;               // first call or long pause: no jump

    update_position();
    float v = target;
    if (v >  LINMOT_MAX_SPEED_MM_S) v =  LINMOT_MAX_SPEED_MM_S;
    if (v < -LINMOT_MAX_SPEED_MM_S) v = -LINMOT_MAX_SPEED_MM_S;
    v = brake_for_limits(v, dt);
    float step = LINMOT_MAX_ACCEL_MM_S2 * dt;
    float delta = v - speed;
    speed += (delta > step) ? step : (delta < -step) ? -step : delta;

    float hz = fabsf(speed) * 1000.0f / LINMOT_UM_PER_PULSE;

    // Interrupts off so an e-stop cannot fall between the check and the register writes.
    Result r;
    __disable_irq();
    if (stopped || hz < 1.0f) {
        r = PwmOut_Stop(&pulses);
    } else {
        bool fwd = speed > 0.0f;
        if (fwd != forward) {               // direction changes only while no pulses are output
            PwmOut_Stop(&pulses);
            update_position();              // the last pulses still belong to the old direction
            set_direction(fwd);
        }
        r = Result_First(PwmOut_SetFrequency(&pulses, hz), PwmOut_Start(&pulses));   // Start: no effect while pulsing
    }
    __enable_irq();
    return r;
}

Result LinMot_PositionMm(float *mm)
{
    update_position();
    *mm = position * (LINMOT_UM_PER_PULSE / 1000.0f);
    return RESULT(RES_OK);
}

Result LinMot_SetZero(void)
{
    update_position();
    position = 0;
    limited = false;
    return RESULT(RES_OK);
}

Result LinMot_SetLimits(float min, float max)
{
    if (min >= max) return RESULT(RES_ERR_KIND);
    minMm = min;
    maxMm = max;
    limited = true;
    return RESULT(RES_OK);
}
