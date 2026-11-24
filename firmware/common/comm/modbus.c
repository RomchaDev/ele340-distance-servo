#include "modbus.h"
#include "crc16.h"

#define FC_READ      0x03u
#define FC_WRITE     0x06u
#define FC_WRITE_MANY 0x10u

#define EX_FUNCTION  0x01u          // illegal function
#define EX_ADDRESS   0x02u          // illegal data address
#define EX_VALUE     0x03u          // illegal data value

#define MAX_READ     125u           // Modbus registers limit per read
#define MAX_WRITE    123u           // per write of several registers

static uint16_t be16(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }   // Modbus is big-endian

// Request length expected for the function: fixed for 03 and 06, from the byte count for 16.
static bool length_ok(const uint8_t *req, uint16_t len)
{
    if (req[1] == FC_READ || req[1] == FC_WRITE) return len == 8;   // addr, fc, 2 x 16 bit, CRC
    if (req[1] == FC_WRITE_MANY) return len >= 9 && len == 9u + req[6]; // + byte count, values
    return true;                            // other functions: answered with an exception
}

// A linear search over the whole map for every register of a 120-register read stalled the 1 ms loop for
// milliseconds (the controller then skipped a distance). Maps indexed by address are found directly.
static ModbusRegister *find(ModbusSlave *m, uint16_t address)
{
    if (address < m->count && m->registers[address].address == address) return &m->registers[address];
    for (uint16_t i = 0; i < m->count; i++)
        if (m->registers[i].address == address) return &m->registers[i];
    return NULL;
}

static Result send(UartKey uartKey, uint8_t *frame, uint16_t n)
{
    uint16_t crc;
    Crc16(frame, n, &crc);
    frame[n++] = (uint8_t)(crc & 0xFF);     // CRC low byte first
    frame[n++] = (uint8_t)(crc >> 8);
    return UART_Send(uartKey, frame, n);
}

Result Modbus_Set(ModbusRegister *reg, uint16_t value)
{
    reg->value = value;
    return RESULT(RES_OK);
}

// Frame: [ADDR | FUNCTION | DATA | CRC]
Result Modbus_Poll(ModbusSlave *m)
{
    // The PC waits for each reply, so a silent line (idle) ends exactly one request.
    // Take idle before draining: once it is set, the whole request is in the buffer.
    bool complete = UART_TakeIdle(m->uartKey).code == RES_OK;

    uint8_t b;
    while (UART_ReadByte(m->uartKey, &b).code == RES_OK) {
        if (m->len < MODBUS_MAX_ADU) m->buf[m->len] = b;
        if (m->len <= MODBUS_MAX_ADU) m->len++;   // one past the buffer: "too long"
    }
    if (!complete) return RESULT(RES_NO_DATA);

    uint16_t len = m->len;
    m->len = 0;
    const uint8_t *req = m->buf;
    bool broken = UART_TakeRxError(m->uartKey).code != RES_OK || len < 4 || len > MODBUS_MAX_ADU;
    if (!broken) {
        uint16_t crc;
        Crc16(req, len - 2u, &crc);
        broken = crc != (req[len - 2u] | (uint16_t)(req[len - 1u] << 8)) || !length_ok(req, len);
    }
    if (broken) {                           // no reply to a corrupt request
        m->stats.errors++;
        return (Result){ .code = RES_ERR_LINK, .err = 1 };
    }
    if (req[0] != MODBUS_SLAVE_ADDR) return RESULT(RES_NO_DATA);
    m->stats.requests++;

    uint8_t function = req[1];
    uint16_t address = be16(&req[2]);       // bytes 2, 3 - register address
    uint16_t arg = be16(&req[4]);           // bytes 4, 5 - count (03, 16) or value (06)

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
            // reply = echo of the request
            for (uint16_t i = 2; i < 6; i++) out[n++] = req[i];
        }
    } else if (function == FC_WRITE_MANY) {
        // byte 6 - byte count, then the values; all are checked before any is stored
        if (arg < 1 || arg > MAX_WRITE || req[6] != 2 * arg) ex = EX_VALUE;
        for (uint16_t i = 0; ex == 0 && i < arg; i++) {
            ModbusRegister *reg = find(m, address + i);
            if (reg == NULL || !reg->writable) ex = EX_ADDRESS;
            else if (reg->validate != NULL) ex = reg->validate(be16(&req[7 + 2 * i]));
        }
        if (ex == 0) {
            for (uint16_t i = 0; i < arg; i++) {
                ModbusRegister *reg = find(m, address + i);
                reg->value = be16(&req[7 + 2 * i]);
                reg->writeCount++;
            }
            // reply: address and count
            for (uint16_t i = 2; i < 6; i++) out[n++] = req[i];
        }
    } else {
        ex = EX_FUNCTION;
    }

    if (ex != 0) {                          // exception: function + 0x80, code
        n = 1;
        out[n++] = function | 0x80u;
        out[n++] = ex;
    }
    return send(m->uartKey, out, n);
}
