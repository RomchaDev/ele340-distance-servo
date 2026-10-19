// Operations of the control node: the only place that lists what runs periodically.

#include "operations_config.h"

#ifndef COMM_TEST                           // real operations; the test ones are in operations_config_test.c
#include "operation_constructors.h"
#include "pid_controller.h"
#include "modbus_registers.h"
#include "app_handlers.h"
#include "stream_messages.h"
#include "linmot.h"
#include "health.h"

PeriodicOperation operations[OPERATION_COUNT];
const int operationCount = OPERATION_COUNT;

void Operations_Init(void)
{
    UART_Init(UART_RS422);                  // baud rates etc. in CubeMX
    UART_Init(UART_PC);
    LinMot_Init();
    Registers_Init();

    //                                                   id                period [ms]  ...
    // RS-422: one operation per message type; each also registers its type as accepted
    operations[OP_ID_DISTANCE]       = MakeUartStreamOperation(OP_ID_DISTANCE,        1, UART_RS422, MSG_DISTANCE,      HandleDistance);
    operations[OP_ID_ACCELERATION]   = MakeUartStreamOperation(OP_ID_ACCELERATION,    1, UART_RS422, MSG_ACCELERATION,  HandleAcceleration);
    operations[OP_ID_SENSOR_STATUS]  = MakeUartStreamOperation(OP_ID_SENSOR_STATUS,  50, UART_RS422, MSG_SENSOR_STATUS, HandleSensorStatus);

    operations[OP_ID_PC_LINK]        = MakeModbusCoreOperation(OP_ID_PC_LINK,         1, UART_PC, registers, REG_COUNT);
    operations[OP_ID_SETPOINT_REG]   = MakeModbusRegOperation (OP_ID_SETPOINT_REG,    5, &registers[REG_SETPOINT],   HandleSetpoint);
    operations[OP_ID_COMMAND_REG]    = MakeModbusRegOperation (OP_ID_COMMAND_REG,    10, &registers[REG_COMMAND],    HandleCommand);
    operations[OP_ID_CONTROLLER_REG] = MakeModbusRegOperation (OP_ID_CONTROLLER_REG, 10, &registers[REG_CONTROLLER], HandleController);

    operations[OP_ID_PID_CONTROLLER] = MakeTaskOperation      (OP_ID_PID_CONTROLLER, PID_PERIOD_MS, HandlePidController);

    //                                                                                   port   pin        trigger inverted
    operations[OP_ID_START_STOP_BUTTON] = MakeGpioOperation(OP_ID_START_STOP_BUTTON, 10, GPIOA, GPIO_PIN_0, true,  false, HandleStartStopButton);  // Discovery USER button, pressed = HIGH
    operations[OP_ID_ESTOP_STATE]       = MakeGpioOperation(OP_ID_ESTOP_STATE,       10, GPIOF, GPIO_PIN_4, false, true,  HandleEstopState);       // SW1, pressed = LOW; the stop itself: estop.c

    operations[OP_ID_HEALTH_CHECK] = MakeTaskOperation(OP_ID_HEALTH_CHECK, HEALTH_PERIOD_MS, HandleHealthCheck);
}

#endif
