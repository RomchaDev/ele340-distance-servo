// Stream protocol on a UART. Frame: START | TYPE | SEQ | LEN | PAYLOAD | CRC16 (low, high),

#ifndef STREAM_H
#define STREAM_H

#include <stdint.h>
#include <stdbool.h>
#include "uart_driver.h"

#define STREAM_START        0xAAu
#define STREAM_HEADER_LEN   4u
#define STREAM_MAX_PAYLOAD  16u
#define STREAM_MAX_FRAME    (STREAM_HEADER_LEN + STREAM_MAX_PAYLOAD + 2u)
#define STREAM_MAX_TYPES    8u      // accepted message types per UART

typedef struct {
    uint8_t type;
    uint8_t seq;
    uint8_t len;
    uint8_t payload[STREAM_MAX_PAYLOAD];
} StreamFrame;

typedef struct {
    uint32_t errors;                // CRC, framing and receive errors
    uint32_t unknownType;           // valid frames of a type nobody takes
    uint32_t lost;                  // frames missing according to SEQ
    uint32_t sendFailed;            // Stream_Send: transmit queue full
} StreamStats;

bool Stream_Accept(UartModule m, uint8_t type);     // creates the slot for a type; false if all slots are used
bool Stream_Take(UartModule m, uint8_t type, StreamFrame *out);   // newest frame of the type, if not taken yet
bool Stream_Send(UartModule m, uint8_t type, const uint8_t *payload, uint8_t len);   // false if not queued
const StreamStats *Stream_Stats(UartModule m);

#endif
