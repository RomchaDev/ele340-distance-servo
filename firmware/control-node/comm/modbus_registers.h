// Modbus register map of the control node. Consecutive, so the PC can read all registers with one
// request. Counters wrap at 65536; the PC computes differences.

#ifndef MODBUS_REGISTERS_H
#define MODBUS_REGISTERS_H

#include "modbus.h"
#include "operations_config.h"
#include "curve.h"

enum {                      // index = address
    REG_SETPOINT,           // 0  read/write: setpoint [mm]
    REG_COMMAND,            // 1  read/write: 0 = stop, 1 = start, 3 = calibrate (the LinMot is at its start now)
    REG_CONTROLLER,         // 2  read/write: 0 = linear, 1 = linearised, 2 = Kalman-filter based
    REG_DISTANCE,           // 3  read only:  distance [mm] from the calibration curve
    REG_DEVIATION,          // 4  read only:  distance - setpoint [mm], signed (two's complement)
    REG_STATE,              // 5  read only:  0 = stopped, 1 = running, 2 = emergency stop, 3 = calibrating
    REG_ACCEL_X,            // 6  read only:  acceleration x [mg], signed
    REG_ACCEL_Y,            // 7  read only:  acceleration y [mg], signed
    REG_ACCEL_Z,            // 8  read only:  acceleration z [mg], signed
    REG_SENSOR_STATE,       // 9  read only:  bit 0 distance out of range, bits 1-7 sensor node flags, bit 15 link lost
    REG_LOST_FRAMES,        // 10 counter:    sensor link, frames missing by SEQ
    REG_RX_ERRORS,          // 11 counter:    sensor link, UART receive, CRC or length errors
    REG_PC_ERRORS,          // 12 counter:    PC link, corrupt requests
    REG_ACCEL_ERRORS,       // 13 counter:    failed accelerometer reads (sensor node)
    REG_RANGE_EVENTS,       // 14 counter:    times the distance went out of range
    REG_DISTANCE_TIMEOUTS,  // 15 counter:    times the distance became older than DISTANCE_TIMEOUT_MS
    REG_FAILED_RUNS,        // 16 counter:    runs of the control node's operations that returned an error
    REG_TEST_COMMAND,       // 17 read/write: for tests; the test configuration decides what a value means
    REG_TEST_VALUE,         // 18 read only:  for tests, e.g. the USER button press duration [ms]
    REG_VOLTAGE,            // 19 read only:  distance sensor voltage at PB1 [0.1 mV]
    REG_SAMPLE_COUNT,       // 20 counter:    voltage frames received, so the PC takes each one once
    REG_LINMOT_POSITION,    // 21 read only:  LinMot position from the zero [0.1 mm], signed
    REG_CAL_TARGET,         // 22 read/write: calibration: LinMot target position [0.1 mm]
    REG_STROKE,             // 23 read/write: usable LinMot stroke [mm], before calibrating
    REG_CURVE_COUNT,        // 24 read/write: curve coefficients, 3-11 (0 = not calibrated); writing stores the curve
    REG_CURVE_INPUT,        // 25 read/write: curve input u: 0 = voltage [V], 1 = 1 / voltage [1/V]
    REG_CURVE_OFFSET,       // 26, 27 float:  x = (u - offset) / scale; floats: high word first
    REG_CURVE_SCALE = REG_CURVE_OFFSET + 2,     // 28, 29 float
    REG_CURVE_COEF = REG_CURVE_SCALE + 2,       // 30-51 float: distance [mm] = c0 + c1 x + c2 x^2 + ...
    REG_MISSED_DEADLINES = REG_CURVE_COEF + 2 * CURVE_MAX_COEFS,   // 52 + OP_ID counter: missed deadlines of each operation
    REG_COUNT = REG_MISSED_DEADLINES + OPERATION_COUNT
};

#define REG_SENSOR_OUT_OF_RANGE 0x0001u     // REG_SENSOR_STATE bit 0, set by the control node
#define REG_SENSOR_LINK_LOST 0x8000u        // REG_SENSOR_STATE bit 15; bits 0-7 are then 0

extern ModbusRegister registers[REG_COUNT];

Result Registers_Init(void);                // sets each register's address to its index

#endif
