// Stream protocol on a UART. Frame: START | TYPE | SEQ | LEN | PAYLOAD | CRC16 (low, high),

#ifndef STREAM_H
#define STREAM_H

#include <stdint.h>
#include <stdbool.h>
#include "result.h"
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

// Statistics of the link, for the diagnostic registers.
typedef struct {
    uint32_t errors;                // CRC, framing and receive errors
    uint32_t unknownType;           // valid frames of a type nobody takes
    uint32_t lost;                  // frames missing according to SEQ
} StreamStats;

Result Stream_Accept(UartKey key, uint8_t type);    // creates the slot for a type; RES_ERR_FULL if all slots are used
Result Stream_Poll(UartKey key);                    // receives all waiting frames into their slots; one caller per UART
Result Stream_Take(UartKey key, uint8_t type, StreamFrame *out);    // newest frame of the type, if not taken yet
Result Stream_Send(UartKey key, uint8_t type, const uint8_t *payload, uint8_t len);  // RES_ERR_SEND if not queued
Result Stream_Stats(UartKey key, StreamStats *out);

#endif
