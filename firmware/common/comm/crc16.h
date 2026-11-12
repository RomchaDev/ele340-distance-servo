// CRC-16/MODBUS (polynomial 0xA001 reflected, initial value 0xFFFF).
// Used for Modbus RTU and for our own RS-422 stream frames.

#ifndef CRC16_H
#define CRC16_H

#include <stdint.h>
#include "result.h"

static inline Result Crc16(const uint8_t *data, uint16_t len, uint16_t *crc)
{
    uint16_t c = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        c ^= data[i];
        for (int bit = 0; bit < 8; bit++)
            c = (c & 1u) ? (c >> 1) ^ 0xA001u : (c >> 1);
    }
    *crc = c;                                       // sent low byte first
    return RESULT(RES_OK);
}

#endif
