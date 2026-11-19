#include "stm32f3xx_hal.h"
#include "uart_driver.h"

#define RX_SIZE 256u
#define TX_SIZE 256u

typedef struct {
    UART_HandleTypeDef *huart;
    uint8_t rx[RX_SIZE];                    // written by the DMA, circular
    uint16_t rxTail;                        // next byte for UART_ReadByte
    uint8_t tx[TX_SIZE];                    // transmit queue, circular; the HAL sends contiguous chunks of it
    volatile uint16_t txHead;               // next free position (UART_Send, main loop)
    volatile uint16_t txTail;               // first byte not sent yet (TX-complete callback)
    volatile uint16_t txChunkLen;           // chunk being sent; 0 = nothing being sent
    volatile bool idle;
    volatile bool rxError;
} Uart;

static Uart uarts[UART_KEY_COUNT];          // one per UART of the node (uart_config.h)

// Starts reception into rx; the HAL interrupts on an idle line and on errors.
static bool start_rx(Uart *u)
{
    u->rxTail = 0;
    // circular DMA: runs until stopped
    return HAL_UARTEx_ReceiveToIdle_DMA(u->huart, u->rx, RX_SIZE) == HAL_OK;
}

Result UART_Init(UartKey key)
{
    uarts[key].huart = uartHandles[key];
    return start_rx(&uarts[key]) ? RESULT(RES_OK) : RESULT(RES_ERR_HW);
}

Result UART_ReadByte(UartKey key, uint8_t *b)
{
    Uart *u = &uarts[key];
    // position the DMA writes next
    uint16_t head = RX_SIZE - __HAL_DMA_GET_COUNTER(u->huart->hdmarx);
    if (head == RX_SIZE) head = 0;
    if (u->rxTail == head) return RESULT(RES_NO_DATA);      // nothing to read
    *b = u->rx[u->rxTail];
    u->rxTail = (u->rxTail + 1u) % RX_SIZE;
    return RESULT(RES_OK);
}

// Sends the queue in one block, up to the buffer end if it wraps.
// Only called while nothing is being sent.
static void start_tx(Uart *u)
{
    uint16_t head = u->txHead, tail = u->txTail;
    if (head == tail) return;   // queue empty
    u->txChunkLen = (head > tail) ? (uint16_t)(head - tail)
                                  : (uint16_t)(TX_SIZE - tail);
    if (HAL_UART_Transmit_IT(u->huart, &u->tx[tail], u->txChunkLen) != HAL_OK)
        u->txChunkLen = 0;  // not started; retried on the next send
}

// Queues the message and returns immediately; the bytes go out in the background.
// The message is queued completely or not at all.
Result UART_Send(UartKey key, const uint8_t *data, uint16_t len)
{
    Uart *u = &uarts[key];
    uint16_t head = u->txHead;
    uint16_t used = (head - u->txTail + TX_SIZE) % TX_SIZE;
    if (len > TX_SIZE - 1u - used) return RESULT(RES_ERR_SEND);    // not enough room

    for (uint16_t i = 0; i < len; i++) {
        u->tx[head] = data[i];
        head = (head + 1u) % TX_SIZE;
    }
    u->txHead = head;           // publish the message only when it is complete

    // Nothing being sent: start now; otherwise the TX-complete callback sends it.
    if (u->txChunkLen == 0) start_tx(u);
    return RESULT(RES_OK);
}

Result UART_TakeIdle(UartKey key)
{
    if (!uarts[key].idle) return RESULT(RES_NO_DATA);
    uarts[key].idle = false;
    return RESULT(RES_OK);
}

Result UART_TakeRxError(UartKey key)
{
    if (!uarts[key].rxError) return RESULT(RES_OK);
    uarts[key].rxError = false;
    return (Result){ .code = RES_ERR_LINK, .err = 1 };
}

// ---------------------------------------------------------------- HAL callbacks (interrupt context)
// Their signatures are fixed by the HAL. Nobody waits for them, so they only set flags, which the
// main context takes with UART_TakeIdle and UART_TakeRxError.

static Uart *find(UART_HandleTypeDef *huart)
{
    for (int i = 0; i < UART_KEY_COUNT; i++)
        if (uarts[i].huart == huart) return &uarts[i];
    return NULL;
}

// Idle line, from the UART's IRQ handler before the HAL's, which then clears the flag. Not from
// HAL_UARTEx_RxEventCallback: the HAL reports no idle event when the data end exactly at the end of
// the circular buffer, so every request ending there was missed (2 of 32 Modbus reads).
void UART_IrqIdle(UART_HandleTypeDef *huart)
{
    Uart *u = find(huart);
    if (u != NULL && __HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE) && __HAL_UART_GET_IT_SOURCE(huart, UART_IT_IDLE))
        u->idle = true;
}

// A chunk has been sent: release it and send the next one, if any.
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    Uart *u = find(huart);
    if (u == NULL) return;
    u->txTail = (u->txTail + u->txChunkLen) % TX_SIZE;
    u->txChunkLen = 0;
    start_tx(u);
}

// Receive error: parity, noise, framing, overrun or DMA.
// The HAL stops the reception, so it is restarted here.
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    Uart *u = find(huart);
    if (u == NULL) return;
    u->rxError = true;
    start_rx(u);
}
