// Modbus register map of the control node; addresses to be fixed with the PC application.
// Consecutive, so the PC can read all registers with one request.

#ifndef MODBUS_REGISTERS_H
#define MODBUS_REGISTERS_H

#include "modbus.h"

enum {                      // index = address
    REG_SETPOINT,           // 0  read/write: setpoint [mm]
    REG_COMMAND,            // 1  read/write: 0 = stop, 1 = start
    REG_CONTROLLER,         // 2  read/write: 0 = linear, 1 = linearised, 2 = Kalman-filter based
    REG_DISTANCE,           // 3  read only:  distance [mm]
    REG_DEVIATION,          // 4  read only:  distance - setpoint [mm], signed (two's complement)
    REG_STATE,              // 5  read only:  0 = stopped, 1 = running, 2 = emergency stop
    REG_COUNT
};

extern ModbusRegister registers[REG_COUNT];

#endif
