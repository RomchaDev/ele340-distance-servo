// UART driver on ST's HAL. RX by circular DMA, so no byte is lost however late the processors run.
// Baud rate, pins, DMA and interrupts are set in CubeMX; the node's UARTs are in uart_config.h.

#ifndef UART_DRIVER_H
#define UART_DRIVER_H

#include <stdint.h>
#include <stdbool.h>
#include "result.h"
#include "uart_config.h"

Result UART_Init(UartKey key);                                     // starts reception; RES_ERR_HW if the HAL refuses

Result UART_ReadByte(UartKey key, uint8_t *b);                     // RES_NO_DATA if no byte waiting
Result UART_Send(UartKey key, const uint8_t *data, uint16_t len);  // queues and returns; RES_ERR_SEND if the queue (255 bytes) is too full

Result UART_TakeIdle(UartKey key);      // RES_OK once per silent period (1 character) after data, else RES_NO_DATA
Result UART_TakeRxError(UartKey key);   // RES_ERR_LINK once after a receive error (parity, noise, framing, overrun or DMA), else RES_OK

void UART_IrqIdle(UART_HandleTypeDef *huart);   // call first in each UART's IRQ handler (stm32f3xx_it.c)

#endif
