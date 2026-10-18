#include "uart_config.h"

extern UART_HandleTypeDef huart3;           // created by CubeMX in main.c

UART_HandleTypeDef *const uartHandles[UART_MODULE_COUNT] = {
    [UART_RS422] = &huart3,
};
