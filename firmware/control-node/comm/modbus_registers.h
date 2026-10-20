// Modbus register map of the control node. Consecutive, so the PC can read all registers with one
// request. Counters wrap at 65536; the PC computes differences.

#ifndef MODBUS_REGISTERS_H
#define MODBUS_REGISTERS_H

#include "modbus.h"
#include "operations_config.h"

enum {                      // index = address
    REG_SETPOINT,           // 0  read/write: setpoint [mm]
    REG_COMMAND,            // 1  read/write: 0 = stop, 1 = start
    REG_CONTROLLER,         // 2  read/write: 0 = linear, 1 = linearised, 2 = Kalman-filter based
    REG_DISTANCE,           // 3  read only:  distance [mm]
    REG_DEVIATION,          // 4  read only:  distance - setpoint [mm], signed (two's complement)
    REG_STATE,              // 5  read only:  0 = stopped, 1 = running, 2 = emergency stop
    REG_ACCEL_X,            // 6  read only:  acceleration x [mg], signed
    REG_ACCEL_Y,            // 7  read only:  acceleration y [mg], signed
    REG_ACCEL_Z,            // 8  read only:  acceleration z [mg], signed
    REG_SENSOR_STATE,       // 9  read only:  bits 0-7 sensor node flags, bit 15 sensor link lost
    REG_LOST_FRAMES,        // 10 counter:    sensor link, frames missing by SEQ
    REG_RX_ERRORS,          // 11 counter:    sensor link, UART receive, CRC or length errors
    REG_PC_ERRORS,          // 12 counter:    PC link, corrupt requests
    REG_ACCEL_ERRORS,       // 13 counter:    failed accelerometer reads (sensor node)
    REG_RANGE_EVENTS,       // 14 counter:    times the distance went out of range (sensor node)
    REG_DISTANCE_TIMEOUTS,  // 15 counter:    times the distance became older than DISTANCE_TIMEOUT_MS
    REG_SOFTWARE_FAULTS,    // 16 counter:    errors returned by the control node's operations; should stay 0
    REG_TEST_COMMAND,       // 17 read/write: for tests; the test configuration decides what a value means
    REG_TEST_VALUE,         // 18 read only:  for tests, e.g. the USER button press duration [ms]
    REG_MISSED_DEADLINES,   // 19 + OP_ID counter: missed deadlines of each operation
    REG_COUNT = REG_MISSED_DEADLINES + OPERATION_COUNT
};

#define REG_SENSOR_LINK_LOST 0x8000u        // REG_SENSOR_STATE bit 15; bits 0-7 are then 0

extern ModbusRegister registers[REG_COUNT];

void Registers_Init(void);                  // sets each register's address to its index

#endif
