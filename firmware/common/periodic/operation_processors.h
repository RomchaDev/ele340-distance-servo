// Processors of the common operation types. Main context only, never from an interrupt.

#ifndef OPERATION_PROCESSORS_H
#define OPERATION_PROCESSORS_H

#include "periodic_operation.h"

Result ProcessGpioOperation(PeriodicOperation *op);
Result ProcessUartStreamOperation(PeriodicOperation *op);
Result ProcessModbusCoreOperation(PeriodicOperation *op);      // one per UART: the Modbus slave
Result ProcessModbusRegOperation(PeriodicOperation *op);       // any number: reacts to PC writes into one register
Result ProcessTaskOperation(PeriodicOperation *op);            // calls its handler every period

#endif
