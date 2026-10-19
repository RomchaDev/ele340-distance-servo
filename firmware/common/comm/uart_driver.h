// UART driver on ST's HAL. RX by circular DMA, so no byte is lost however late the processors run.
// Baud rate, pins, DMA and interrupts are set in CubeMX; the node's UARTs are in uart_config.h.

#ifndef UART_DRIVER_H
#define UART_DRIVER_H

#include <stdint.h>
#include <stdbool.h>
#include "uart_config.h"

void UART_Init(UartKey key);                                     // starts reception

bool UART_ReadByte(UartKey key, uint8_t *b);                     // false if no byte waiting
bool UART_Send(UartKey key, const uint8_t *data, uint16_t len);  // queues and returns; false if the queue (255 bytes) is too full

bool UART_TakeIdle(UartKey key);        // true once per silent period (1 character) after data (then cleared)
bool UART_TakeRxError(UartKey key);     // true after a receive error (parity, noise, framing, overrun or DMA) since the last call (then cleared)

#endif
