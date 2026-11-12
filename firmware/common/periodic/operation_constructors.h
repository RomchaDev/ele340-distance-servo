// Constructors of the common operation types, the only way to create an operation. Each sets the
// processor matching its data, so the two cannot be mismatched. The operation is written to *op.

#ifndef OPERATION_CONSTRUCTORS_H
#define OPERATION_CONSTRUCTORS_H

#include "periodic_operation.h"

Result MakeGpioOperation(PeriodicOperation *op, int id, uint32_t periodMs,
                         GPIO_TypeDef *port, uint16_t pin, bool isTrigger, bool isInverted,
                         GpioOperationHandler handler);

// One per UART, before the stream operations of that UART: they take what it receives.
Result MakeStreamCoreOperation(PeriodicOperation *op, int id, uint32_t periodMs, UartKey uartKey);

// Also creates the slot for `type` on `uartKey` (RES_ERR_FULL if none is left); frames of types
// nobody takes are dropped.
Result MakeUartStreamOperation(PeriodicOperation *op, int id, uint32_t periodMs, UartKey uartKey,
                               uint8_t type, UartStreamOperationHandler handler);

Result MakeModbusCoreOperation(PeriodicOperation *op, int id, uint32_t periodMs, UartKey uartKey,
                               ModbusRegister *registers, uint16_t count);

Result MakeModbusRegOperation(PeriodicOperation *op, int id, uint32_t periodMs,
                              const ModbusRegister *reg, ModbusRegOperationHandler handler);

// Calls `handler` every period, e.g. a controller.
Result MakeTaskOperation(PeriodicOperation *op, int id, uint32_t periodMs, TaskOperationHandler handler);

#endif
