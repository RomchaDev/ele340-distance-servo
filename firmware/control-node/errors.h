// Errors and warnings of the servo (docs/error-handling.md): one bit each, in REG_ERRORS (active now) and
// REG_ERRORS_LATCHED (occurred since the PC last cleared it). The PC holds the texts; the LEDs summarise.

#ifndef ERRORS_H
#define ERRORS_H

#include <stdint.h>
#include <stdbool.h>
#include "result.h"

enum {
    // Block running: no start while active; the servo stops if one appears while running
    ERR_NO_CURVE        = 1u << 0,          // no calibration curve stored
    ERR_NO_ZERO         = 1u << 1,          // no zero taken since power-up (drive homed, stroke written)
    ERR_ESTOP           = 1u << 2,          // SW1 pressed, until released
    ERR_SENSOR_LINK     = 1u << 3,          // no status frame from the sensor node for 150 ms
    ERR_DRIVE           = 1u << 4,          // pulses sent, but the distance did not change; until the next start
    // Hold: the servo stays on with speed 0 and goes on by itself when it clears
    ERR_TOO_CLOSE       = 1u << 5,          // distance below the curve's range (target too close)
    ERR_TOO_FAR         = 1u << 6,          // distance beyond the curve's range (too far, or sensor disconnected)
    ERR_OUT_OF_REACH    = 1u << 7,          // the LinMot at a soft limit while the error stays large
    // Warnings: the servo keeps running
    ERR_SENSOR_LINK_ERRORS = 1u << 8,       // receive errors or lost frames on the sensor link
    ERR_PC_LINK_ERRORS  = 1u << 9,          // corrupt requests from the PC
    ERR_MISSED_DEADLINE = 1u << 10,         // an operation was not run before its next period, while running
    ERR_SENSOR_NODE     = 1u << 11,         // the sensor node reports a fault (accelerometer, start-up)
    ERR_RETURN_LINK     = 1u << 12,         // the sensor node gets no panel state from the control node
    ERR_LIST_DEFAULTS   = 1u << 13,         // the controller list in flash was invalid: the presets were loaded
};

#define ERR_BLOCKING (ERR_NO_CURVE | ERR_NO_ZERO | ERR_ESTOP | ERR_SENSOR_LINK | ERR_DRIVE)
#define ERR_HOLDING  (ERR_TOO_CLOSE | ERR_TOO_FAR | ERR_OUT_OF_REACH)
#define ERR_LINKS    (ERR_SENSOR_LINK_ERRORS | ERR_PC_LINK_ERRORS | ERR_RETURN_LINK)
#define ERR_SETUP    (ERR_NO_CURVE | ERR_NO_ZERO)   // states of the setup, not latched: they are true at every power-up

Result Errors_Set(uint16_t bits, bool active);  // active bits are latched too (except ERR_SETUP)
Result Errors_Latch(uint16_t bits);             // an event: latched only
Result Errors_Active(uint16_t *out);
Result HandleErrorsClear(uint16_t value);       // REG_ERRORS_LATCHED written: clears the bits written

#endif
