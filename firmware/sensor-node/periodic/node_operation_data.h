// Operation types of the sensor node.

#ifndef NODE_OPERATION_DATA_H
#define NODE_OPERATION_DATA_H

#include <stdint.h>

typedef struct {
    uint16_t tenthMv;               // last voltage sent [0.1 mV]
} DistanceOperationData;

typedef union {
    DistanceOperationData distance;
} NodeOperationData;

#endif
