// Operation IDs of the sensor node: index into `operations`, in run order.

#ifndef OPERATIONS_CONFIG_H
#define OPERATIONS_CONFIG_H

#include "periodic_operation.h"
#include "build_config.h"

#ifdef COMM_TEST
#include "operations_config_test.h"         // the test operation list instead
#else
enum {
    OP_ID_DISTANCE,
    OP_ID_ACCELERATION,
    OP_ID_SENSOR_STATUS,
    OPERATION_COUNT
};
#endif

extern PeriodicOperation operations[OPERATION_COUNT];
extern const int operationCount;

void Operations_Init(void);

#endif
