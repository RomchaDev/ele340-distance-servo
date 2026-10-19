// Modbus register map of the control node, with the rules for values written by the PC.

#include "modbus_registers.h"

// Validators: run before a write from the PC is stored and answered. Only accept or reject;
// acting on the value is done by the Modbus register operations (app_handlers.c).

static uint8_t validate_setpoint(uint16_t value)
{
    return (value >= 200 && value <= 1500) ? 0 : MODBUS_EX_ILLEGAL_VALUE;   // sensor's valid range 20-150 cm; TODO setpoint range
}

static uint8_t validate_command(uint16_t value)
{
    return (value <= 1) ? 0 : MODBUS_EX_ILLEGAL_VALUE;                      // 0 = stop, 1 = start
}

static uint8_t validate_controller(uint16_t value)
{
    return (value <= 2) ? 0 : MODBUS_EX_ILLEGAL_VALUE;                      // 0 linear, 1 linearised, 2 Kalman
}

// Registers not listed are read-only and start at 0.
ModbusRegister registers[REG_COUNT] = {
    [REG_SETPOINT]     = { .writable = true, .validate = validate_setpoint, .value = 500 },   // TODO default setpoint
    [REG_COMMAND]      = { .writable = true, .validate = validate_command },
    [REG_CONTROLLER]   = { .writable = true, .validate = validate_controller },
    [REG_TEST_COMMAND] = { .writable = true },                                            // every value accepted
};

void Registers_Init(void)
{
    for (uint16_t i = 0; i < REG_COUNT; i++)
        registers[i].address = i;
}
