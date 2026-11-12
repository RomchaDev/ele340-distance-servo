#include "messages.h"

Result Report_Voltage(uint16_t tenthMv)
{
    uint8_t p[STREAM_MAX_PAYLOAD], len;
    Encode_Voltage(tenthMv, p, &len);
    return Stream_Send(UART_RS422, MSG_VOLTAGE, p, len);
}

Result Report_Acceleration(const Acceleration *a)
{
    uint8_t p[STREAM_MAX_PAYLOAD], len;
    Encode_Acceleration(a, p, &len);
    return Stream_Send(UART_RS422, MSG_ACCELERATION, p, len);
}

Result Report_SensorStatus(const SensorStatus *s)
{
    uint8_t p[STREAM_MAX_PAYLOAD], len;
    Encode_SensorStatus(s, p, &len);
    return Stream_Send(UART_RS422, MSG_SENSOR_STATUS, p, len);
}
