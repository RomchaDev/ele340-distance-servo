// Operation IDs of the control node: index into `operations`, in run order.

#ifndef OPERATIONS_CONFIG_H
#define OPERATIONS_CONFIG_H

#include "periodic_operation.h"
#include "build_config.h"

#ifdef COMM_TEST
#include "operations_config_test.h"         // the test operation list instead
#else
enum {
    OP_ID_DISTANCE,         // before the controllers: distance and acceleration are their inputs
    OP_ID_ACCELERATION,
    OP_ID_SENSOR_STATUS,
    OP_ID_PC_LINK,          // before the register operations: a write is handled in the same pass
    OP_ID_SETPOINT_REG,
    OP_ID_COMMAND_REG,
    OP_ID_CONTROLLER_REG,
    OP_ID_PID_CONTROLLER,   // controllers: alternatives, only one enabled
    OP_ID_START_STOP_BUTTON,
    OP_ID_ESTOP_STATE,
    OP_ID_HEALTH_CHECK,     // last: sees the state after everything else in the pass
    OPERATION_COUNT         // new operations go above, at the end: the PC finds missed deadlines by OP_ID
};
#endif

extern PeriodicOperation operations[OPERATION_COUNT];
extern const int operationCount;

void Operations_Init(void);

#endif
