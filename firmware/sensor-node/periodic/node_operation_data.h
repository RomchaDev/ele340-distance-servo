// Operation types of the sensor node.

#ifndef NODE_OPERATION_DATA_H
#define NODE_OPERATION_DATA_H

#include <stdint.h>

typedef struct {
    int16_t distanceMm;             // last distance sent
} DistanceOperationData;

typedef union {
    DistanceOperationData distance;
} NodeOperationData;

#endif
