// Operation types of the control node. None yet; a C union needs at least one member.

#ifndef NODE_OPERATION_DATA_H
#define NODE_OPERATION_DATA_H

#include <stdint.h>

typedef union {
    uint8_t unused;
} NodeOperationData;

#endif
