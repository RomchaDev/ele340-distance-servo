// Timer test of the control node (build switch TIMER_TEST), instead of the real operations.
// The USER button steps the LinMot pulse output through TEST_BASE_HZ x 1, 2, 4 ... and back.

#include "operations_config.h"

#ifdef TIMER_TEST
#include "operation_constructors.h"
#include "pwm_out.h"

#define TEST_BASE_HZ   2500.0f              // 2.5, 5 and 10 kHz
#define TEST_DOUBLINGS 2                    // doublings, then back to TEST_BASE_HZ

#define MARKER_PORT GPIOE
#define MARKER_PIN  GPIO_PIN_9              // LD3, high while writing: scope trigger

extern TIM_HandleTypeDef htim3;            // CubeMX: TIM3 CH1 on PB4

PeriodicOperation operations[OPERATION_COUNT];
const int operationCount = OPERATION_COUNT;

static PwmOut testOut;
static int step;                            // frequency = TEST_BASE_HZ x 2^step

// The timer keeps running: the new frequency starts with its next period.
static Result HandleTestButton(bool pressed)
{
    if (!pressed) return RESULT(RES_OK);
    step = (step + 1) % (TEST_DOUBLINGS + 1);
    HAL_GPIO_WritePin(MARKER_PORT, MARKER_PIN, GPIO_PIN_SET);
    Result r = PwmOut_SetFrequency(&testOut, TEST_BASE_HZ * (float)(1u << step));
    HAL_GPIO_WritePin(MARKER_PORT, MARKER_PIN, GPIO_PIN_RESET);
    return r;
}

Result Operations_Init(void)
{
    Result r = PwmOut_Init(&testOut, &htim3);
    r = Result_First(r, PwmOut_SetFrequency(&testOut, TEST_BASE_HZ));
    r = Result_First(r, PwmOut_Start(&testOut));

    //                                                            id             period [ms]  ...
    return Result_First(r, MakeGpioOperation(&operations[OP_ID_TEST_BUTTON], OP_ID_TEST_BUTTON, 10,
                                             GPIOA, GPIO_PIN_0, true, false, HandleTestButton));   // USER button, pressed = HIGH
}

#endif
