// Modbus register map of the control node (docs/communication.md). Consecutive, so the PC reads
// blocks with one request. Counters wrap at 65536. Floats: two registers, high word first.

#ifndef MODBUS_REGISTERS_H
#define MODBUS_REGISTERS_H

#include "modbus.h"
#include "operations_config.h"
#include "curve.h"
#include "recorder.h"
#include "controller.h"

// Controller id 1..CTRL_SLOTS: flags (messages.h SETUP_...), then floats Kp [1/s], Ti [s], Td [s], Tf [s],
// sigmaA [mm/s^2]. Writable only while stopped; the selected one cannot be deleted.
#define SETUP_REGS 11u
#define REG_SETUP(id) (REG_SETUPS + SETUP_REGS * ((id) - 1u))

enum {                      // index = address
    REG_SETPOINT,           // 0  r/w  [mm]
    REG_COMMAND,            // 1  r/w  0 stop, 1 run, 3 calibrate, 4 open-loop test
    REG_CONTROLLER,         // 2  r/w  selected controller, 1..CTRL_SLOTS, only one in the list
    REG_DISTANCE,           // 3  r    [mm]
    REG_DEVIATION,          // 4  r    distance - setpoint [mm], signed
    REG_STATE,              // 5  r    0 stopped, 1 running, 2 e-stop, 3 calibrating, 4 open loop
    REG_ACCEL_X,            // 6  r    [mg], signed
    REG_ACCEL_Y,            // 7
    REG_ACCEL_Z,            // 8
    REG_ERRORS,             // 9  r    active errors and warnings, one bit each (errors.h)
    REG_LOST_FRAMES,        // 10 counter, sensor link: frames missing by SEQ
    REG_RX_ERRORS,          // 11 counter, sensor link: UART, CRC or length errors
    REG_PC_ERRORS,          // 12 counter, PC link: corrupt requests
    REG_ACCEL_ERRORS,       // 13 counter, failed accelerometer reads
    REG_RANGE_EVENTS,       // 14 counter, distance out of range
    REG_DISTANCE_TIMEOUTS,  // 15 counter, distance older than DISTANCE_TIMEOUT_MS
    REG_FAILED_RUNS,        // 16 counter, operation runs that returned an error
#if defined(COMM_TEST)
    REG_TEST_COMMAND,       // communication test only
    REG_TEST_VALUE,
#endif
    REG_VOLTAGE,            // 17 r    sensor voltage [0.1 mV]
    REG_SAMPLE_COUNT,       // 18 counter, voltage frames
    REG_LINMOT_POSITION,    // 19 r    [0.1 mm] from the zero, signed
    REG_CAL_TARGET,         // 20 r/w  calibration: LinMot target [0.1 mm]
    REG_STROKE,             // 21 r/w  usable stroke [mm]; writing it takes the zero here
    REG_CURVE_COUNT,        // 22 r/w  curve coefficients, 3-11, 0 = not calibrated; writing it stores the curve
    REG_CURVE_INPUT,        // 23 r/w  0: u = voltage [V], 1: u = 1 / voltage [1/V]
    REG_CURVE_OFFSET,       // 24-25 float: x = (u - offset) / scale
    REG_CURVE_SCALE = REG_CURVE_OFFSET + 2,         // 26-27 float
    REG_CURVE_COEF = REG_CURVE_SCALE + 2,           // 28-49 float: distance = c0 + c1 x + c2 x^2 + ...
    REG_SETUPS = REG_CURVE_COEF + 2 * CURVE_MAX_COEFS,  // 50-104 r/w  controller list (REG_SETUP)
    REG_TEST_SPEED = REG_SETUPS + CTRL_SLOTS * SETUP_REGS,  // 105 r/w  open-loop test speed [mm/s], signed
    REG_SPEED_COMMAND,                              // 106 r    speed commanded to the LinMot [mm/s], signed
    REG_REC_CONTROL,                                // 107 r/w  recorder: 1 start (clears), 0 stop
    REG_REC_COUNT,                                  // 108 r    samples recorded
    REG_REC_EVENT_MS,                               // 109 r    ms from the start to the last setpoint or test speed write
    REG_REC_INDEX,                                  // 110 r/w  first sample of the readout window
    REG_REC_WINDOW,                                 // 111-230 r  REC_WINDOW_SAMPLES x REC_VALUES
    REG_ERRORS_LATCHED = REG_REC_WINDOW + REC_WINDOW_SAMPLES * REC_VALUES,     // 231 r/w  errors since the PC cleared them; writing clears the bits written
    REG_MISSED_DEADLINES,                           // 232 + OP_ID counter
    REG_COUNT = REG_MISSED_DEADLINES + OPERATION_COUNT
};

extern ModbusRegister registers[REG_COUNT];

Result Registers_Init(void);

#endif
