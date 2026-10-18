// UARTs of the control node.

#ifndef UART_CONFIG_H
#define UART_CONFIG_H

#include "stm32f3xx_hal.h"

typedef enum {
    UART_PC,        // M2 <-> PC, through the FT232R (UM232R) on the shield
    UART_RS422,     // M1 <-> M2, through the ADM3488 on ELE340_GRSN
    UART_MODULE_COUNT
} UartModule;

extern UART_HandleTypeDef *const uartHandles[UART_MODULE_COUNT];

#endif
