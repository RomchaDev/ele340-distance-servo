// Message types and payload layouts on the RS-422 link, shared by both nodes so encoder and decoder
// cannot drift apart. Payloads are little-endian.

#ifndef STREAM_MESSAGES_H
#define STREAM_MESSAGES_H

#include <stdint.h>
#include <stdbool.h>
#include "stream.h"

#define MSG_DISTANCE       0x01u    // distance [mm], int16 (2 bytes)
#define MSG_SENSOR_STATUS  0x02u    // state / fault code of the sensor node (1 byte)
#define MSG_ACCELERATION   0x03u    // acceleration x, y, z [mg], each int16 (6 bytes)

// MSG_SENSOR_STATUS bits; 0 = OK
#define SENSOR_STATUS_DISTANCE_RANGE 0x01u  // distance outside 20-150 cm (value clamped)
#define SENSOR_STATUS_ACCEL_ERROR    0x02u  // accelerometer not readable
#define SENSOR_STATUS_INIT_ERROR     0x04u  // filter clock, ADC or accelerometer did not start

typedef struct {
    int16_t x, y, z;                // [mg]
} Acceleration;

// Encode_...: write the payload, return its length. Decode_...: false if the payload is malformed.
uint8_t Encode_Distance(int16_t mm, uint8_t *payload);
uint8_t Encode_Acceleration(const Acceleration *a, uint8_t *payload);
uint8_t Encode_SensorStatus(uint8_t code, uint8_t *payload);

bool Decode_Distance(const StreamFrame *f, int16_t *mm);
bool Decode_Acceleration(const StreamFrame *f, Acceleration *out);
bool Decode_SensorStatus(const StreamFrame *f, uint8_t *code);

#endif
