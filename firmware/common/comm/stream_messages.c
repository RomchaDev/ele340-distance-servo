#include "stream_messages.h"

#define VOLTAGE_LEN       2u
#define ACCELERATION_LEN  6u
#define SENSOR_STATUS_LEN 3u
#define PANEL_STATE_LEN   2u
#define PANEL_REQUEST_LEN 2u

static void put_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v & 0xFF); p[1] = (uint8_t)(v >> 8); }
static uint16_t get_u16(const uint8_t *p)   { return (uint16_t)(p[0] | (p[1] << 8)); }
static void put_i16(uint8_t *p, int16_t v)  { put_u16(p, (uint16_t)v); }
static int16_t get_i16(const uint8_t *p)    { return (int16_t)get_u16(p); }

#define MALFORMED ((Result){ .code = RES_ERR_LINK, .err = 1 })    // valid frame, wrong payload length

Result Encode_Voltage(uint16_t tenthMv, uint8_t *payload, uint8_t *len)
{
    put_u16(&payload[0], tenthMv);
    *len = VOLTAGE_LEN;
    return RESULT(RES_OK);
}

Result Encode_Acceleration(const Acceleration *a, uint8_t *payload, uint8_t *len)
{
    put_i16(&payload[0], a->x);
    put_i16(&payload[2], a->y);
    put_i16(&payload[4], a->z);
    *len = ACCELERATION_LEN;
    return RESULT(RES_OK);
}

Result Encode_SensorStatus(const SensorStatus *s, uint8_t *payload, uint8_t *len)
{
    payload[0] = s->flags;
    put_u16(&payload[1], s->accelErrors);
    *len = SENSOR_STATUS_LEN;
    return RESULT(RES_OK);
}

Result Encode_PanelState(const PanelState *s, uint8_t *payload, uint8_t *len)
{
    payload[0] = s->controller;
    payload[1] = s->listMask;
    *len = PANEL_STATE_LEN;
    return RESULT(RES_OK);
}

Result Encode_PanelRequest(const PanelRequest *q, uint8_t *payload, uint8_t *len)
{
    payload[0] = q->action;
    payload[1] = q->number;
    *len = PANEL_REQUEST_LEN;
    return RESULT(RES_OK);
}

Result Decode_Voltage(const StreamFrame *f, uint16_t *tenthMv)
{
    if (f->len != VOLTAGE_LEN) return MALFORMED;
    *tenthMv = get_u16(&f->payload[0]);
    return RESULT(RES_OK);
}

Result Decode_Acceleration(const StreamFrame *f, Acceleration *out)
{
    if (f->len != ACCELERATION_LEN) return MALFORMED;
    out->x = get_i16(&f->payload[0]);
    out->y = get_i16(&f->payload[2]);
    out->z = get_i16(&f->payload[4]);
    return RESULT(RES_OK);
}

Result Decode_SensorStatus(const StreamFrame *f, SensorStatus *out)
{
    if (f->len != SENSOR_STATUS_LEN) return MALFORMED;
    out->flags = f->payload[0];
    out->accelErrors = get_u16(&f->payload[1]);
    return RESULT(RES_OK);
}

Result Decode_PanelState(const StreamFrame *f, PanelState *out)
{
    if (f->len != PANEL_STATE_LEN) return MALFORMED;
    out->controller = f->payload[0];
    out->listMask = f->payload[1];
    return RESULT(RES_OK);
}

Result Decode_PanelRequest(const StreamFrame *f, PanelRequest *out)
{
    if (f->len != PANEL_REQUEST_LEN) return MALFORMED;
    out->action = f->payload[0];
    out->number = f->payload[1];
    return RESULT(RES_OK);
}
