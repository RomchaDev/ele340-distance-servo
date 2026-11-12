#include "operation_constructors.h"
#include "operation_processors.h"

Result MakeGpioOperation(PeriodicOperation *op, int id, uint32_t periodMs,
                         GPIO_TypeDef *port, uint16_t pin, bool isTrigger, bool isInverted,
                         GpioOperationHandler handler)
{
    *op = (PeriodicOperation){
        .id = id, .enabled = true, .period = periodMs, .processor = ProcessGpioOperation,
        .data.gpio = { .port = port, .pin = pin, .isTrigger = isTrigger,
                       .isInverted = isInverted, .handler = handler },
    };
    return RESULT(RES_OK);
}

Result MakeStreamCoreOperation(PeriodicOperation *op, int id, uint32_t periodMs, UartKey uartKey)
{
    *op = (PeriodicOperation){
        .id = id, .enabled = true, .period = periodMs, .processor = ProcessStreamCoreOperation,
        .data.streamCore = { .uartKey = uartKey },
    };
    return RESULT(RES_OK);
}

Result MakeUartStreamOperation(PeriodicOperation *op, int id, uint32_t periodMs, UartKey uartKey,
                               uint8_t type, UartStreamOperationHandler handler)
{
    *op = (PeriodicOperation){
        .id = id, .enabled = true, .period = periodMs, .processor = ProcessUartStreamOperation,
        .data.uartStream = { .uartKey = uartKey, .type = type, .handler = handler },
    };
    return Stream_Accept(uartKey, type);
}

Result MakeModbusCoreOperation(PeriodicOperation *op, int id, uint32_t periodMs, UartKey uartKey,
                               ModbusRegister *registers, uint16_t count)
{
    *op = (PeriodicOperation){
        .id = id, .enabled = true, .period = periodMs, .processor = ProcessModbusCoreOperation,
        .data.modbusCore.slave = { .uartKey = uartKey, .registers = registers, .count = count },
    };
    return RESULT(RES_OK);
}

Result MakeModbusRegOperation(PeriodicOperation *op, int id, uint32_t periodMs,
                              const ModbusRegister *reg, ModbusRegOperationHandler handler)
{
    *op = (PeriodicOperation){
        .id = id, .enabled = true, .period = periodMs, .processor = ProcessModbusRegOperation,
        .data.modbusReg = { .reg = reg, .handler = handler,
                            .lastSeen = reg->writeCount },  // earlier writes do not trigger
    };
    return RESULT(RES_OK);
}

Result MakeTaskOperation(PeriodicOperation *op, int id, uint32_t periodMs, TaskOperationHandler handler)
{
    *op = (PeriodicOperation){
        .id = id, .enabled = true, .period = periodMs, .processor = ProcessTaskOperation,
        .data.task = { .handler = handler },
    };
    return RESULT(RES_OK);
}
