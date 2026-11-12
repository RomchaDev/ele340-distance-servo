// Communication test of the sensor node (build switch COMM_TEST), instead of the real
// operations. RS-422, both directions: the USER button toggles an LED on the control node and back.

#include "operations_config.h"

#ifdef COMM_TEST
#include "operation_constructors.h"
#include "stream_messages.h"

#define LED_PORT GPIOE
#define TEST_LED GPIO_PIN_9                 // LD3, red: toggles on each test message from the control node

PeriodicOperation operations[OPERATION_COUNT];
const int operationCount = OPERATION_COUNT;

static Result HandleTestButton(bool pressed)    // the control node toggles its LED
{
    return pressed ? Stream_Send(UART_RS422, MSG_TEST_BUTTON, NULL, 0) : RESULT(RES_OK);
}

static Result HandleTestMessage(const StreamFrame *frame)
{
    (void)frame;
    HAL_GPIO_TogglePin(LED_PORT, TEST_LED);
    return RESULT(RES_OK);
}

#define OP(id) &operations[id], id          // the first two arguments of every constructor

Result Operations_Init(void)
{
    Result r = UART_Init(UART_RS422);

    //                                                         id              period [ms]  ...
    r = Result_First(r, MakeStreamCoreOperation(OP(OP_ID_CONTROL_LINK),  1, UART_RS422));
    r = Result_First(r, MakeUartStreamOperation(OP(OP_ID_TEST_MESSAGE), 10, UART_RS422, MSG_TEST_BUTTON, HandleTestMessage));
    return Result_First(r, MakeGpioOperation   (OP(OP_ID_TEST_BUTTON),  10, GPIOA, GPIO_PIN_0, true, false, HandleTestButton));   // USER button, pressed = HIGH
}

#endif
