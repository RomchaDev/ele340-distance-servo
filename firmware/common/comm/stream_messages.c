#include "stream_messages.h"

#define DISTANCE_LEN      2u
#define ACCELERATION_LEN  6u
#define SENSOR_STATUS_LEN 1u

static void put_i16(uint8_t *p, int16_t v)  { p[0] = (uint8_t)(v & 0xFF); p[1] = (uint8_t)((uint16_t)v >> 8); }
static int16_t get_i16(const uint8_t *p)    { return (int16_t)(p[0] | (p[1] << 8)); }

uint8_t Encode_Distance(int16_t mm, uint8_t *payload)
{
    put_i16(&payload[0], mm);
    return DISTANCE_LEN;
}

uint8_t Encode_Acceleration(const Acceleration *a, uint8_t *payload)
{
    put_i16(&payload[0], a->x);
    put_i16(&payload[2], a->y);
    put_i16(&payload[4], a->z);
    return ACCELERATION_LEN;
}

uint8_t Encode_SensorStatus(uint8_t code, uint8_t *payload)
{
    payload[0] = code;
    return SENSOR_STATUS_LEN;
}

bool Decode_Distance(const StreamFrame *f, int16_t *mm)
{
    if (f->len != DISTANCE_LEN) return false;
    *mm = get_i16(&f->payload[0]);
    return true;
}

bool Decode_Acceleration(const StreamFrame *f, Acceleration *out)
{
    if (f->len != ACCELERATION_LEN) return false;
    out->x = get_i16(&f->payload[0]);
    out->y = get_i16(&f->payload[2]);
    out->z = get_i16(&f->payload[4]);
    return true;
}

bool Decode_SensorStatus(const StreamFrame *f, uint8_t *code)
{
    if (f->len != SENSOR_STATUS_LEN) return false;
    *code = f->payload[0];
    return true;
}
