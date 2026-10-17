// CRC-16/MODBUS (polynomial 0xA001 reflected, initial value 0xFFFF).
// Used for Modbus RTU and for our own RS-422 stream frames.

#ifndef CRC16_H
#define CRC16_H

#include <stdint.h>

static inline uint16_t Crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; bit++)
            crc = (crc & 1u) ? (crc >> 1) ^ 0xA001u : (crc >> 1);
    }
    return crc;                                    // sent low byte first
}

#endif
