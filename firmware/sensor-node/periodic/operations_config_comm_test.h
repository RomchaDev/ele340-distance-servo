// Operation IDs of the sensor node's communication test (build switch COMM_TEST).

#ifndef OPERATIONS_CONFIG_COMM_TEST_H
#define OPERATIONS_CONFIG_COMM_TEST_H

enum {
    OP_ID_CONTROL_LINK,     // before the stream operation: receives what it takes
    OP_ID_TEST_MESSAGE,
    OP_ID_TEST_BUTTON,
    OPERATION_COUNT
};

#endif
