// Result of a call, shared by all layers. Every public module function returns one; values go
// through output arguments. The caller decides what a code means for it.

#ifndef RESULT_H
#define RESULT_H

#include <stdint.h>

typedef enum {
    RES_OK,
    RES_NO_DATA,        // nothing new; not an error
    RES_DISABLED,       // not active (disabled, not initialised); not an error
    RES_ERR_KIND,       // wrong operation type, invalid ID or argument
    RES_ERR_FULL,       // no free slot
    RES_ERR_SEND,       // message could not be queued for sending
    RES_ERR_HW,         // hardware access failed
    RES_ERR_LINK        // received data broken (receive error, CRC, length); err = number of errors
} ResultCode;

typedef struct {
    ResultCode code;
    int32_t err;        // optional detail
} Result;

#define RESULT(c) ((Result){ .code = (c), .err = 0 })

// The first error of several calls, e.g. during initialisation: r = Result_First(r, Call());
static inline Result Result_First(Result kept, Result next)
{
    return kept.code == RES_OK ? next : kept;
}

#endif
