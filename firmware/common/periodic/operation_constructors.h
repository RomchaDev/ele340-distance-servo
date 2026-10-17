// Constructors of the common operation types, the only way to create an operation. Each sets the
// processor matching its data, so the two cannot be mismatched.

#ifndef OPERATION_CONSTRUCTORS_H
#define OPERATION_CONSTRUCTORS_H

#include "periodic_operation.h"

PeriodicOperation MakeGpioOperation(int id, uint32_t periodMs,
                                    GPIO_TypeDef *port, uint16_t pin, bool isTrigger, bool isInverted,
                                    GpioOperationHandler handler);

// Also creates the slot for `type` on `module`; frames of types nobody takes are dropped.
PeriodicOperation MakeUartStreamOperation(int id, uint32_t periodMs, UartModule module, uint8_t type,
                                          UartStreamOperationHandler handler);

PeriodicOperation MakeModbusCoreOperation(int id, uint32_t periodMs, UartModule module,
                                          ModbusRegister *registers, uint16_t count);

PeriodicOperation MakeModbusRegOperation(int id, uint32_t periodMs, const ModbusRegister *reg,
                                         ModbusRegOperationHandler handler);

// Calls `handler` every period, e.g. a controller.
PeriodicOperation MakeTaskOperation(int id, uint32_t periodMs, TaskOperationHandler handler);

#endif
