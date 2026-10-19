// Communication test of the sensor node (COMM_TEST in build_config.h), instead of the real
// operations. RS-422, both directions: the USER button toggles an LED on the control node and back.

#include "operations_config.h"

#ifdef COMM_TEST
#include "operation_constructors.h"
#include "stream_messages.h"

#define LED_PORT GPIOE
#define TEST_LED GPIO_PIN_9                 // LD3, red: toggles on each test message from the control node

PeriodicOperation operations[OPERATION_COUNT];
const int operationCount = OPERATION_COUNT;

static void HandleTestButton(bool pressed)  // the control node toggles its LED
{
    if (pressed) Stream_Send(UART_RS422, MSG_TEST_BUTTON, NULL, 0);
}

static void HandleTestMessage(const StreamFrame *frame)
{
    (void)frame;
    HAL_GPIO_TogglePin(LED_PORT, TEST_LED);
}

void Operations_Init(void)
{
    UART_Init(UART_RS422);

    //                                                     id              period [ms]  ...
    operations[OP_ID_TEST_MESSAGE] = MakeUartStreamOperation(OP_ID_TEST_MESSAGE, 10, UART_RS422, MSG_TEST_BUTTON, HandleTestMessage);
    operations[OP_ID_TEST_BUTTON]  = MakeGpioOperation      (OP_ID_TEST_BUTTON,  10, GPIOA, GPIO_PIN_0, true, false, HandleTestButton);   // USER button, pressed = HIGH
}

#endif
