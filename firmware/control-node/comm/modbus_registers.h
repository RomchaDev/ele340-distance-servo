// Modbus register map of the control node. Consecutive, so the PC can read all registers with one
// request. Counters wrap at 65536; the PC computes differences.

#ifndef MODBUS_REGISTERS_H
#define MODBUS_REGISTERS_H

#include "modbus.h"
#include "operations_config.h"
#include "curve.h"
#include "recorder.h"

enum {                      // index = address
    REG_SETPOINT,           // 0  read/write: setpoint [mm]
    REG_COMMAND,            // 1  read/write: 0 = stop, 1 = start, 3 = calibrate, 4 = open-loop test (the LinMot is at its zero now)
    REG_CONTROLLER,         // 2  read/write: 0 = PID, 1 = PID with the predictor (controllers/pid_controller.c)
    REG_DISTANCE,           // 3  read only:  distance [mm] from the calibration curve
    REG_DEVIATION,          // 4  read only:  distance - setpoint [mm], signed (two's complement)
    REG_STATE,              // 5  read only:  0 = stopped, 1 = running, 2 = emergency stop, 3 = calibrating, 4 = open loop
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
    REG_PID_KP = REG_CURVE_COEF + 2 * CURVE_MAX_COEFS,  // 52, 53 float read/write: Kp [(mm/s)/mm]
    REG_PID_TI = REG_PID_KP + 2,                // 54, 55 float: Ti [s], 0 = no integral action
    REG_PID_TD = REG_PID_TI + 2,                // 56, 57 float: Td [s], 0 = no derivative action
    REG_PID_TF = REG_PID_TD + 2,                // 58, 59 float: Tf [s], filter of the measurement for the D term
    REG_KALMAN_SIGMA_A = REG_PID_TF + 2,        // 60, 61 float read/write: Kalman hand acceleration sigmaA [mm/s^2]
    REG_TEST_SPEED = REG_KALMAN_SIGMA_A + 2,    // 62 read/write: open-loop test speed [mm/s], signed, -500..500
    REG_SPEED_COMMAND,                          // 63 read only:  speed commanded to the LinMot [mm/s], signed
    REG_REC_CONTROL,                            // 64 read/write: recorder: 1 = start (clears), 0 = stop; reads 0 when full
    REG_REC_COUNT,                              // 65 read only:  samples recorded
    REG_REC_EVENT_MS,                           // 66 read only:  ms from the start to the last test speed or setpoint write
    REG_REC_INDEX,                              // 67 read/write: first sample of the readout window
    REG_REC_WINDOW,                             // 68-187 read only: REC_WINDOW_SAMPLES samples of REC_VALUES values
    REG_MISSED_DEADLINES = REG_REC_WINDOW + REC_WINDOW_SAMPLES * REC_VALUES,   // 188 + OP_ID counter: missed deadlines
    REG_COUNT = REG_MISSED_DEADLINES + OPERATION_COUNT
};

#define REG_SENSOR_OUT_OF_RANGE 0x0001u     // REG_SENSOR_STATE bit 0, set by the control node
#define REG_SENSOR_LINK_LOST 0x8000u        // REG_SENSOR_STATE bit 15; bits 0-7 are then 0

extern ModbusRegister registers[REG_COUNT];

Result Registers_Init(void);                // sets each register's address to its index

#endif
