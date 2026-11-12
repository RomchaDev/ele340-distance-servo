// Message types and payload layouts on the RS-422 link, shared by both nodes so encoder and decoder
// cannot drift apart. Payloads are little-endian.

#ifndef STREAM_MESSAGES_H
#define STREAM_MESSAGES_H

#include <stdint.h>
#include <stdbool.h>
#include "stream.h"

#define MSG_VOLTAGE        0x01u    // distance sensor voltage at PB1 [0.1 mV], uint16 (2 bytes)
#define MSG_SENSOR_STATUS  0x02u    // SensorStatus: flags (1 byte), one uint16 counter (3 bytes)
#define MSG_ACCELERATION   0x03u    // acceleration x, y, z [mg], each int16 (6 bytes)
#define MSG_TEST_BUTTON    0x10u    // communication test: the sender's USER button was pressed (no payload)

// SensorStatus.flags; 0 = OK. Bit 0 is not used by the sensor node: the control node, which
// converts the voltage, reports the distance range there.
#define SENSOR_STATUS_ACCEL_NOT_RESPONDING  0x02u  // several accelerometer reads in a row failed
#define SENSOR_STATUS_INIT_ERROR            0x04u  // filter clock, ADC or accelerometer did not start

typedef struct {
    int16_t x, y, z;                // [mg]
} Acceleration;

// Counters count since start-up and wrap at 65536.
typedef struct {
    uint8_t flags;                  // SENSOR_STATUS_... bits
    uint16_t accelErrors;           // failed accelerometer reads
} SensorStatus;

// Encode_...: write the payload and its length. Decode_...: RES_ERR_LINK if the payload is malformed.
Result Encode_Voltage(uint16_t tenthMv, uint8_t *payload, uint8_t *len);
Result Encode_Acceleration(const Acceleration *a, uint8_t *payload, uint8_t *len);
Result Encode_SensorStatus(const SensorStatus *s, uint8_t *payload, uint8_t *len);

Result Decode_Voltage(const StreamFrame *f, uint16_t *tenthMv);
Result Decode_Acceleration(const StreamFrame *f, Acceleration *out);
Result Decode_SensorStatus(const StreamFrame *f, SensorStatus *out);

#endif
