// Operation IDs of the sensor node: index into `operations`, in run order.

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
    OP_ID_CONTROL_LINK,     // before the stream operation: receives what it takes
    OP_ID_PANEL_STATE,
    OP_ID_DISTANCE,
    OP_ID_ACCELERATION,
    OP_ID_SENSOR_STATUS,
    OP_ID_USER_BUTTON,
    OPERATION_COUNT
};
#endif

extern PeriodicOperation operations[OPERATION_COUNT];
extern const int operationCount;

Result Operations_Init(void);

#endif
