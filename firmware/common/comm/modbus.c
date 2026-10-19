#include "modbus.h"
#include "crc16.h"

#define FC_READ      0x03u
#define FC_WRITE     0x06u

#define EX_FUNCTION  0x01u          // illegal function
#define EX_ADDRESS   0x02u          // illegal data address
#define EX_VALUE     0x03u          // illegal data value

#define MAX_READ     125u           // Modbus registers limit per read

static uint16_t be16(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }   // Modbus is big-endian

static ModbusRegister *find(ModbusSlave *m, uint16_t address)
{
    for (uint16_t i = 0; i < m->count; i++)
        if (m->registers[i].address == address) return &m->registers[i];
    return NULL;
}

static void send(UartKey uartKey, uint8_t *frame, uint16_t n)
{
    uint16_t crc = Crc16(frame, n);
    frame[n++] = (uint8_t)(crc & 0xFF);     // CRC low byte first
    frame[n++] = (uint8_t)(crc >> 8);
    UART_Send(uartKey, frame, n);
}

void Modbus_Set(ModbusRegister *reg, uint16_t value)
{
    reg->value = value;
}

// Frame: [ADDR | FUNCTION | DATA | CRC]
Result Modbus_Poll(ModbusSlave *m)
{
    // Idle before draining: once idle is set, the whole request is already in the buffer.
    bool complete = UART_TakeIdle(m->uartKey); // The PC waits for each reply, so a silent line (idle) ends exactly one request.

    uint8_t b;
    while (UART_ReadByte(m->uartKey, &b)) {
        if (m->len < MODBUS_MAX_ADU) m->buf[m->len] = b;
        if (m->len <= MODBUS_MAX_ADU) m->len++;   // count one past the buffer: marks "too long"
    }
    if (!complete) return RESULT(RES_NO_DATA);

    uint16_t len = m->len;
    m->len = 0;
    const uint8_t *req = m->buf;
    bool broken = UART_TakeRxError(m->uartKey)
               || len != 8                  // both functions: addr, fc, 2 x 16 bit, CRC
               || Crc16(req, 6) != (req[6] | (uint16_t)(req[7] << 8));
    if (broken) {                           // no reply to a corrupt request
        m->stats.errors++;
        return RESULT(RES_NO_DATA);
    }
    if (req[0] != MODBUS_SLAVE_ADDR) return RESULT(RES_NO_DATA);
    m->stats.requests++;

    uint8_t function = req[1];
    uint16_t address = be16(&req[2]);       // bytes 2, 3 - register address
    uint16_t arg = be16(&req[4]);           // bytes 4, 5 - READ: number of registers, WRITE: value

    uint8_t out[MODBUS_MAX_ADU];
    uint16_t n = 0;
    out[n++] = MODBUS_SLAVE_ADDR;
    out[n++] = function;
    uint8_t ex = 0;

    if (function == FC_READ) {
        if (arg < 1 || arg > MAX_READ) ex = EX_VALUE;
        for (uint16_t i = 0; ex == 0 && i < arg; i++)
            if (find(m, address + i) == NULL) ex = EX_ADDRESS;
        if (ex == 0) {
            out[n++] = (uint8_t)(2 * arg);
            for (uint16_t i = 0; i < arg; i++) {
                uint16_t v = find(m, address + i)->value;
                out[n++] = (uint8_t)(v >> 8);
                out[n++] = (uint8_t)(v & 0xFF);
            }
        }
    } else if (function == FC_WRITE) {
        ModbusRegister *reg = find(m, address);
        if (reg == NULL || !reg->writable) ex = EX_ADDRESS;
        else if (reg->validate != NULL) ex = reg->validate(arg);
        if (ex == 0) {
            reg->value = arg;
            reg->writeCount++;
            for (uint16_t i = 2; i < 6; i++) out[n++] = req[i];   // reply = echo of the request
        }
    } else {
        ex = EX_FUNCTION;
    }

    if (ex != 0) {                          // exception reply: function + 0x80, exception code
        n = 1;
        out[n++] = function | 0x80u;
        out[n++] = ex;
    }
    send(m->uartKey, out, n);
    return RESULT(RES_OK);
}
