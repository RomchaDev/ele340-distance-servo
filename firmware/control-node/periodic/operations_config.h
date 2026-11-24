// Operation IDs of the control node: index into `operations`, in run order.

#ifndef OPERATIONS_CONFIG_H
#define OPERATIONS_CONFIG_H

#include "periodic_operation.h"
#include "build_config.h"

#if defined(COMM_TEST)                      // a test operation list instead
#include "operations_config_comm_test.h"
#elif defined(TIMER_TEST)
#include "operations_config_timer_test.h"
#else
enum {
    OP_ID_SENSOR_LINK,      // before the stream operations: receives what they take
    OP_ID_VOLTAGE,          // before the controllers: distance and acceleration are their inputs
    OP_ID_ACCELERATION,
    OP_ID_SENSOR_STATUS,
    OP_ID_PC_LINK,          // before the register operations: a write is handled in the same pass
    OP_ID_SETPOINT_REG,
    OP_ID_COMMAND_REG,
    OP_ID_CONTROLLER_REG,
    OP_ID_STROKE_REG,
    OP_ID_CAL_TARGET_REG,
    OP_ID_TEST_SPEED_REG,
    OP_ID_REC_CONTROL_REG,
    OP_ID_REC_INDEX_REG,
    OP_ID_CURVE_REG,
    OP_ID_PID_CONTROLLER,   // controllers: alternatives, only one enabled
    OP_ID_CALIBRATION,      // drives the LinMot in calibration mode instead of the controllers
    OP_ID_OPEN_LOOP,        // drives the LinMot in open-loop test mode instead of the controllers
    OP_ID_LINMOT,           // after the operations that set its speed
    OP_ID_START_STOP_BUTTON,
    OP_ID_ESTOP_STATE,
    OP_ID_HEALTH_CHECK,     // last: sees the state after everything else in the pass
    OPERATION_COUNT         // the PC finds missed deadlines by OP_ID (REG_MISSED_DEADLINES + OP_ID)
};
#endif

extern PeriodicOperation operations[OPERATION_COUNT];
extern const int operationCount;

Result Operations_Init(void);

#endif
