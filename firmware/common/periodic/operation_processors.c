#include "operation_processors.h"

Result ProcessGpioOperation(PeriodicOperation *op)
{
    if (op->processor != ProcessGpioOperation) return RESULT(RES_ERR_KIND);
    GpioOperationData *g = &op->data.gpio;

    bool value = ((g->port->IDR >> g->pin) & 1u) != 0;
    value ^= g->isInverted;

    if (g->handler && (!g->isTrigger || value != g->lastValue))
        g->handler(value);
    g->lastValue = value;
    return RESULT(RES_OK);
}

// Link errors are counted in Stream_Stats(), not returned: they belong to the link, not one consumer.
Result ProcessUartStreamOperation(PeriodicOperation *op)
{
    if (op->processor != ProcessUartStreamOperation) return RESULT(RES_ERR_KIND);
    UartStreamOperationData *s = &op->data.uartStream;

    StreamFrame f;
    if (!Stream_Take(s->module, s->type, &f)) return RESULT(RES_NO_DATA);
    if (s->handler) s->handler(&f);
    return RESULT(RES_OK);
}

Result ProcessModbusCoreOperation(PeriodicOperation *op)
{
    if (op->processor != ProcessModbusCoreOperation) return RESULT(RES_ERR_KIND);
    return Modbus_Poll(&op->data.modbusCore.slave);
}

// Several writes between runs give one call with the newest value. A write counter, not a value
// comparison, so writing the same value twice (e.g. "start" again) triggers twice.
Result ProcessModbusRegOperation(PeriodicOperation *op)
{
    if (op->processor != ProcessModbusRegOperation) return RESULT(RES_ERR_KIND);
    ModbusRegOperationData *s = &op->data.modbusReg;

    if (s->reg->writeCount == s->lastSeen) return RESULT(RES_NO_DATA);
    s->lastSeen = s->reg->writeCount;
    s->handler(s->reg->value);
    return RESULT(RES_OK);
}

Result ProcessTaskOperation(PeriodicOperation *op)
{
    if (op->processor != ProcessTaskOperation) return RESULT(RES_ERR_KIND);
    op->data.task.handler();
    return RESULT(RES_OK);
}
