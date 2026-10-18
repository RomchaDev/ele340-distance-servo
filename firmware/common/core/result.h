// Result of a processing step, shared by all layers.

#ifndef RESULT_H
#define RESULT_H

#include <stdint.h>

typedef enum {
    RES_OK,
    RES_NO_DATA,        // nothing new; not an error
    RES_DISABLED,       // operation is disabled; not an error
    RES_ERR_KIND,       // processor called with an operation of another type (or invalid ID)
    RES_ERR_CRC,
    RES_ERR_FRAME,      // malformed frame (bad length, too long)
    RES_ERR_OVERRUN,    // receive error in the driver
    RES_ERR_SEND,       // message could not be queued for sending
    RES_ERR_HW
} ResultCode;

typedef struct {
    ResultCode code;
    int32_t err;        // optional detail
} Result;

#define RESULT(c) ((Result){ .code = (c), .err = 0 })

#endif
