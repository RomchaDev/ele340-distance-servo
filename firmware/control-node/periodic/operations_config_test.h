// Operation IDs of the control node's communication test (COMM_TEST in build_config.h).

#ifndef OPERATIONS_CONFIG_TEST_H
#define OPERATIONS_CONFIG_TEST_H

enum {
    OP_ID_PC_LINK,          // before the register operation: a write is handled in the same pass
    OP_ID_TEST_COMMAND_REG,
    OP_ID_TEST_MESSAGE,
    OP_ID_TEST_BUTTON,
    OPERATION_COUNT
};

#endif
