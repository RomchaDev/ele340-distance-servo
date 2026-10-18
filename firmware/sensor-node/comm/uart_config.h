// UARTs of the sensor node.

#ifndef UART_CONFIG_H
#define UART_CONFIG_H

#include "stm32f3xx_hal.h"

typedef enum {
    UART_RS422,     // M1 <-> M2, through the ADM3488 on ELE340_GRSN
    UART_MODULE_COUNT
} UartModule;

extern UART_HandleTypeDef *const uartHandles[UART_MODULE_COUNT];

#endif
