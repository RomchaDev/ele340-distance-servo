// Communication test of the control node (COMM_TEST in build_config.h), instead of the real
// operations. RS-422, both directions: the USER button toggles an LED on the sensor node and back.
// PC link: the PC writes letters to REG_TEST_COMMAND and reads the press duration from REG_TEST_VALUE.

#include "operations_config.h"

#ifdef COMM_TEST
#include "operation_constructors.h"
#include "modbus_registers.h"
#include "stream_messages.h"

#define TEST_CMD_TOGGLE 'k'                 // from the PC: toggle the PC test LED
#define TEST_CMD_RESET  'r'                 // from the PC: clear the press duration

#define LED_PORT        GPIOE
#define SENSOR_TEST_LED GPIO_PIN_9          // LD3, red: toggles on each test message from the sensor node
#define PC_TEST_LED     GPIO_PIN_10         // LD5, orange: toggles on each TEST_CMD_TOGGLE

PeriodicOperation operations[OPERATION_COUNT];
const int operationCount = OPERATION_COUNT;

static uint32_t pressTick;

// Press: the sensor node toggles its LED. Release: the press duration is shown to the PC.
static void HandleTestButton(bool pressed)
{
    if (pressed) {
        pressTick = HAL_GetTick();
        Stream_Send(UART_RS422, MSG_TEST_BUTTON, NULL, 0);
    } else {
        uint32_t ms = HAL_GetTick() - pressTick;
        Modbus_Set(&registers[REG_TEST_VALUE], ms > 0xFFFFu ? 0xFFFFu : (uint16_t)ms);
    }
}

static void HandleTestMessage(const StreamFrame *frame)
{
    (void)frame;
    HAL_GPIO_TogglePin(LED_PORT, SENSOR_TEST_LED);
}

static void HandleTestCommand(uint16_t value)
{
    if (value == TEST_CMD_TOGGLE) HAL_GPIO_TogglePin(LED_PORT, PC_TEST_LED);
    else if (value == TEST_CMD_RESET) Modbus_Set(&registers[REG_TEST_VALUE], 0);
}

void Operations_Init(void)
{
    UART_Init(UART_RS422);
    UART_Init(UART_PC);
    Registers_Init();

    //                                                         id                  period [ms]  ...
    operations[OP_ID_PC_LINK]          = MakeModbusCoreOperation(OP_ID_PC_LINK,           1, UART_PC, registers, REG_COUNT);
    operations[OP_ID_TEST_COMMAND_REG] = MakeModbusRegOperation (OP_ID_TEST_COMMAND_REG, 10, &registers[REG_TEST_COMMAND], HandleTestCommand);
    operations[OP_ID_TEST_MESSAGE]     = MakeUartStreamOperation(OP_ID_TEST_MESSAGE,     10, UART_RS422, MSG_TEST_BUTTON, HandleTestMessage);
    operations[OP_ID_TEST_BUTTON]      = MakeGpioOperation      (OP_ID_TEST_BUTTON,      10, GPIOA, GPIO_PIN_0, true, false, HandleTestButton);   // USER button, pressed = HIGH
}

#endif
