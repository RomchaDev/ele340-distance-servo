#include "operation_constructors.h"
#include "operation_processors.h"

PeriodicOperation MakeGpioOperation(int id, uint32_t periodMs,
                                    GPIO_TypeDef *port, uint16_t pin, bool isTrigger, bool isInverted,
                                    GpioOperationHandler handler)
{
    return (PeriodicOperation){
        .id = id, .enabled = true, .period = periodMs, .processor = ProcessGpioOperation,
        .data.gpio = { .port = port, .pin = pin, .isTrigger = isTrigger,
                       .isInverted = isInverted, .handler = handler },
    };
}

PeriodicOperation MakeUartStreamOperation(int id, uint32_t periodMs, UartKey uartKey, uint8_t type,
                                          UartStreamOperationHandler handler)
{
    Stream_Accept(uartKey, type);
    return (PeriodicOperation){
        .id = id, .enabled = true, .period = periodMs, .processor = ProcessUartStreamOperation,
        .data.uartStream = { .uartKey = uartKey, .type = type, .handler = handler },
    };
}

PeriodicOperation MakeModbusCoreOperation(int id, uint32_t periodMs, UartKey uartKey,
                                          ModbusRegister *registers, uint16_t count)
{
    return (PeriodicOperation){
        .id = id, .enabled = true, .period = periodMs, .processor = ProcessModbusCoreOperation,
        .data.modbusCore.slave = { .uartKey = uartKey, .registers = registers, .count = count },
    };
}

PeriodicOperation MakeModbusRegOperation(int id, uint32_t periodMs, const ModbusRegister *reg,
                                         ModbusRegOperationHandler handler)
{
    return (PeriodicOperation){
        .id = id, .enabled = true, .period = periodMs, .processor = ProcessModbusRegOperation,
        .data.modbusReg = { .reg = reg, .handler = handler,
                               .lastSeen = reg->writeCount },   // earlier writes do not trigger
    };
}

PeriodicOperation MakeTaskOperation(int id, uint32_t periodMs, TaskOperationHandler handler)
{
    return (PeriodicOperation){
        .id = id, .enabled = true, .period = periodMs, .processor = ProcessTaskOperation,
        .data.task = { .handler = handler },
    };
}
