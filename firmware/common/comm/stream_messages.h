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
#define MSG_PANEL_STATE    0x04u    // control -> sensor node: PanelState (2 bytes), every 50 ms
#define MSG_PANEL_REQUEST  0x05u    // sensor -> control node: PanelRequest (2 bytes), sent 3 times per button gesture
#define MSG_TEST_BUTTON    0x10u    // communication test: the sender's USER button was pressed (no payload)

// SensorStatus.flags; 0 = OK. Bit 0 is not used by the sensor node: the control node, which
// converts the voltage, reports the distance range there.
#define SENSOR_STATUS_ACCEL_NOT_RESPONDING  0x02u  // several accelerometer reads in a row failed
#define SENSOR_STATUS_INIT_ERROR            0x04u  // filter clock, ADC or accelerometer did not start
#define SENSOR_STATUS_CONTROL_LINK_LOST     0x08u  // no MSG_PANEL_STATE from the control node for 150 ms

#define PANEL_CONTROLLERS      5u   // controller ids the sensor node can show, one LED each
#define PANEL_NEXT_CONTROLLER  1u   // PanelRequest.action
#define PANEL_TAKE_ZERO        2u

typedef struct {
    int16_t x, y, z;                // [mg]
} Acceleration;

// Counters count since start-up and wrap at 65536.
typedef struct {
    uint8_t flags;                  // SENSOR_STATUS_... bits
    uint16_t accelErrors;           // failed accelerometer reads
} SensorStatus;

typedef struct {
    uint8_t controller;             // selected id, 1..PANEL_CONTROLLERS
    uint8_t listMask;               // bit id - 1: the id is in the list
} PanelState;

typedef struct {
    uint8_t action;                 // PANEL_NEXT_CONTROLLER or PANEL_TAKE_ZERO
    uint8_t number;                 // +1 per gesture: the control node acts once per number
} PanelRequest;

// Encode_...: write the payload and its length. Decode_...: RES_ERR_LINK if the payload is malformed.
Result Encode_Voltage(uint16_t tenthMv, uint8_t *payload, uint8_t *len);
Result Encode_Acceleration(const Acceleration *a, uint8_t *payload, uint8_t *len);
Result Encode_SensorStatus(const SensorStatus *s, uint8_t *payload, uint8_t *len);
Result Encode_PanelState(const PanelState *s, uint8_t *payload, uint8_t *len);
Result Encode_PanelRequest(const PanelRequest *q, uint8_t *payload, uint8_t *len);

Result Decode_Voltage(const StreamFrame *f, uint16_t *tenthMv);
Result Decode_Acceleration(const StreamFrame *f, Acceleration *out);
Result Decode_SensorStatus(const StreamFrame *f, SensorStatus *out);
Result Decode_PanelState(const StreamFrame *f, PanelState *out);
Result Decode_PanelRequest(const StreamFrame *f, PanelRequest *out);

#endif
