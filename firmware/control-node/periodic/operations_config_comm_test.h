// Operation IDs of the control node's communication test (build switch COMM_TEST).

#ifndef OPERATIONS_CONFIG_COMM_TEST_H
#define OPERATIONS_CONFIG_COMM_TEST_H

enum {
    OP_ID_SENSOR_LINK,      // before the stream operation: receives what it takes
    OP_ID_PC_LINK,          // before the register operation: a write is handled in the same pass
    OP_ID_TEST_COMMAND_REG,
    OP_ID_TEST_MESSAGE,
    OP_ID_TEST_BUTTON,
    OPERATION_COUNT
};

#endif
