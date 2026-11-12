// Communication test of the control node (build switch COMM_TEST), instead of the real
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
static Result HandleTestButton(bool pressed)
{
    if (pressed) {
        pressTick = HAL_GetTick();
        return Stream_Send(UART_RS422, MSG_TEST_BUTTON, NULL, 0);
    }
    uint32_t ms = HAL_GetTick() - pressTick;
    return Modbus_Set(&registers[REG_TEST_VALUE], ms > 0xFFFFu ? 0xFFFFu : (uint16_t)ms);
}

static Result HandleTestMessage(const StreamFrame *frame)
{
    (void)frame;
    HAL_GPIO_TogglePin(LED_PORT, SENSOR_TEST_LED);
    return RESULT(RES_OK);
}

static Result HandleTestCommand(uint16_t value)
{
    if (value == TEST_CMD_TOGGLE) HAL_GPIO_TogglePin(LED_PORT, PC_TEST_LED);
    else if (value == TEST_CMD_RESET) return Modbus_Set(&registers[REG_TEST_VALUE], 0);
    return RESULT(RES_OK);
}

#define OP(id) &operations[id], id          // the first two arguments of every constructor

Result Operations_Init(void)
{
    Result r = UART_Init(UART_RS422);
    r = Result_First(r, UART_Init(UART_PC));
    r = Result_First(r, Registers_Init());

    //                                                             id                  period [ms]  ...
    r = Result_First(r, MakeStreamCoreOperation(OP(OP_ID_SENSOR_LINK),       1, UART_RS422));
    r = Result_First(r, MakeModbusCoreOperation(OP(OP_ID_PC_LINK),           1, UART_PC, registers, REG_COUNT));
    r = Result_First(r, MakeModbusRegOperation (OP(OP_ID_TEST_COMMAND_REG), 10, &registers[REG_TEST_COMMAND], HandleTestCommand));
    r = Result_First(r, MakeUartStreamOperation(OP(OP_ID_TEST_MESSAGE),     10, UART_RS422, MSG_TEST_BUTTON, HandleTestMessage));
    return Result_First(r, MakeGpioOperation   (OP(OP_ID_TEST_BUTTON),      10, GPIOA, GPIO_PIN_0, true, false, HandleTestButton));   // USER button, pressed = HIGH
}

#endif
