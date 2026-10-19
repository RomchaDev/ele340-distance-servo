// Message types and payload layouts on the RS-422 link, shared by both nodes so encoder and decoder
// cannot drift apart. Payloads are little-endian.

#ifndef STREAM_MESSAGES_H
#define STREAM_MESSAGES_H

#include <stdint.h>
#include <stdbool.h>
#include "stream.h"

#define MSG_DISTANCE       0x01u    // distance [mm], int16 (2 bytes)
#define MSG_SENSOR_STATUS  0x02u    // SensorStatus: flags (1 byte), two uint16 counters (5 bytes)
#define MSG_ACCELERATION   0x03u    // acceleration x, y, z [mg], each int16 (6 bytes)
#define MSG_TEST_BUTTON    0x10u    // communication test: the sender's USER button was pressed (no payload)

// SensorStatus.flags; 0 = OK
#define SENSOR_STATUS_DISTANCE_RANGE        0x01u  // distance outside 20-150 cm (value clamped) or sensor disconnected
#define SENSOR_STATUS_ACCEL_NOT_RESPONDING  0x02u  // several accelerometer reads in a row failed
#define SENSOR_STATUS_INIT_ERROR            0x04u  // filter clock, ADC or accelerometer did not start

typedef struct {
    int16_t x, y, z;                // [mg]
} Acceleration;

// Counters count since start-up and wrap at 65536.
typedef struct {
    uint8_t flags;                  // SENSOR_STATUS_... bits
    uint16_t accelErrors;           // failed accelerometer reads
    uint16_t rangeEvents;           // times the distance went out of range
} SensorStatus;

// Encode_...: write the payload, return its length. Decode_...: false if the payload is malformed.
uint8_t Encode_Distance(int16_t mm, uint8_t *payload);
uint8_t Encode_Acceleration(const Acceleration *a, uint8_t *payload);
uint8_t Encode_SensorStatus(const SensorStatus *s, uint8_t *payload);

bool Decode_Distance(const StreamFrame *f, int16_t *mm);
bool Decode_Acceleration(const StreamFrame *f, Acceleration *out);
bool Decode_SensorStatus(const StreamFrame *f, SensorStatus *out);

#endif
