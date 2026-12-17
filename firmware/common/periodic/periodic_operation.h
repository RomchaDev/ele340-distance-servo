// Periodic operation types. `processor` identifies which member of `data` is used (no type tag).
// Each node adds its own types in node_operation_data.h. Handlers return a Result like any
// public function; the processor passes it on to the scheduler.

#ifndef PERIODIC_OPERATION_H
#define PERIODIC_OPERATION_H

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include "stm32f3xx_hal.h"
#include "result.h"
#include "uart_driver.h"
#include "stream.h"
#include "modbus.h"

// ---------------------------------------------------------------- GPIO

typedef Result (*GpioOperationHandler)(bool value);

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;               // HAL pin mask, e.g. GPIO_PIN_4
    bool isTrigger;             // true: call the handler only when the value changes
    bool isInverted;
    bool lastValue;             // internal state
    GpioOperationHandler handler;        // optional (NULL allowed)
} GpioOperationData;

// ---------------------------------------------------------------- stream core operation
// One per UART: receives all frames of the link into the slots of their types.

typedef struct {
    UartKey uartKey;
} StreamCoreOperationData;

// ---------------------------------------------------------------- UART stream, one operation per message type
// Takes the newest frame of its type from the slot the stream core operation filled.

typedef Result (*UartStreamOperationHandler)(const StreamFrame *frame);

typedef struct {
    UartKey uartKey;
    uint8_t type;                   // message type this operation takes
    UartStreamOperationHandler handler;          // optional (NULL allowed)
} UartStreamOperationData;

// ---------------------------------------------------------------- Modbus core operation (the Modbus slave)

typedef struct {
    ModbusSlave slave;
} ModbusCoreOperationData;

// ---------------------------------------------------------------- Modbus register operation
// Reacts to PC writes into one register; the register's validator has already checked the value.

typedef Result (*ModbusRegOperationHandler)(uint16_t value);

typedef struct {
    const ModbusRegister *reg;
    ModbusRegOperationHandler handler;        // required
    uint16_t lastSeen;              // internal: reg->writeCount at the last run
} ModbusRegOperationData;

// ---------------------------------------------------------------- task
// Calls its handler every period, e.g. a controller.

typedef Result (*TaskOperationHandler)(void);

typedef struct {
    TaskOperationHandler handler;   // required
} TaskOperationData;

// ---------------------------------------------------------------- node-specific types

#include "node_operation_data.h"    // provided by each node: NodeOperationData

// ---------------------------------------------------------------- periodic operation

typedef struct PeriodicOperation PeriodicOperation;
typedef Result (*Processor)(PeriodicOperation *op);

typedef union {
    GpioOperationData gpio;
    StreamCoreOperationData streamCore;
    UartStreamOperationData uartStream;
    ModbusCoreOperationData modbusCore;
    ModbusRegOperationData modbusReg;
    TaskOperationData task;
    NodeOperationData node;         // the node's own operation types
} PeriodicOperationData;

struct PeriodicOperation {
    int id;
    volatile bool enabled;          // SysTick and the scheduler skip it if false; allows to skip undefined structs (undefined => enabled == false)
    uint32_t period;                // in SysTick ticks (ms)
    volatile uint32_t ticks;        // shared with SysTick ISR
    volatile bool due;              // set by SysTick, cleared when the processor runs
    volatile uint32_t waited;       // ms since `due` was set
    volatile uint32_t missedCount;  // runs that waited MISS_AFTER_MS or longer: deadline missed
    uint32_t errorCount;            // failed runs (error results)
    Processor processor;            // does the operation's work; one function per operation type
    PeriodicOperationData data;     // type-specific data: one union member per operation type
};

#endif
