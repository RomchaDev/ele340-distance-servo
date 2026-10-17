#include "uart_config.h"

extern UART_HandleTypeDef huart2;           // created by CubeMX in main.c
extern UART_HandleTypeDef huart3;

UART_HandleTypeDef *const uartHandles[UART_MODULE_COUNT] = {
    [UART_PC]    = &huart2,
    [UART_RS422] = &huart3,
};
