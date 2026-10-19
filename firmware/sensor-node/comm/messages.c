#include "messages.h"

Result Report_Distance(int16_t mm)
{
    uint8_t p[STREAM_MAX_PAYLOAD];
    uint8_t len = Encode_Distance(mm, p);
    return Stream_Send(UART_RS422, MSG_DISTANCE, p, len);
}

Result Report_Acceleration(const Acceleration *a)
{
    uint8_t p[STREAM_MAX_PAYLOAD];
    uint8_t len = Encode_Acceleration(a, p);
    return Stream_Send(UART_RS422, MSG_ACCELERATION, p, len);
}

Result Report_SensorStatus(const SensorStatus *s)
{
    uint8_t p[STREAM_MAX_PAYLOAD];
    uint8_t len = Encode_SensorStatus(s, p);
    return Stream_Send(UART_RS422, MSG_SENSOR_STATUS, p, len);
}
