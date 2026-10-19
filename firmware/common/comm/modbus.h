// Modbus slave reduced to two functions: 03 read registers, 06 write one register.
// Frame: [ADDR | FUNCTION | DATA | CRC]

#ifndef MODBUS_H
#define MODBUS_H

#include <stdint.h>
#include <stdbool.h>
#include "result.h"
#include "uart_driver.h"

#define MODBUS_MAX_ADU    256u      // address + function + data + CRC
#define MODBUS_SLAVE_ADDR 1u

#define MODBUS_EX_ILLEGAL_VALUE 0x03u   // exception code for a rejected value

typedef uint8_t (*ModbusValidator)(uint16_t value); // Called before a write from the PC is stored and answered

// Registers are accessed from the main context only.
typedef struct {
    uint16_t address;
    bool writable;                  // false: read-only for the PC
    ModbusValidator validate;       // optional (NULL = every value accepted)
    uint16_t value;
    uint16_t writeCount;            // +1 on every accepted write from the PC
} ModbusRegister;

typedef struct {
    uint32_t errors;                // CRC, length and receive errors
    uint32_t requests;              // valid requests to this slave, all answered
} ModbusStats;

typedef struct {
    UartKey uartKey;
    ModbusRegister *registers;
    uint16_t count;
    uint8_t buf[MODBUS_MAX_ADU];    // request being assembled
    uint16_t len;                   // bytes received; > MODBUS_MAX_ADU = request too long
    ModbusStats stats;
} ModbusSlave;

// Handles a request if a complete one has arrived: read or write the registers, send the reply.
// RES_OK: a request was answered, else RES_NO_DATA. Link errors are counted in `stats`, never returned.
Result Modbus_Poll(ModbusSlave *s);

// Sets a value from the application; the PC sees it on its next read. writeCount is unchanged.
void Modbus_Set(ModbusRegister *reg, uint16_t value);

#endif
