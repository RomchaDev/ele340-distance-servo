// The servo's controllers: distance -> LinMot speed, once per new distance. A list of CTRL_SLOTS
// setups (messages.h: Kalman or low-pass, Smith or not, gains) in registers, saved to flash; the
// PC adds, edits and deletes them. A new chip starts with three presets.

#ifndef CONTROLLER_H
#define CONTROLLER_H

#include <stdint.h>
#include <stdbool.h>
#include "result.h"

#define CTRL_SLOTS     5u                   // ids 1-5, one LED each on the sensor node
#define CTRL_DEFAULT   1u                   // selected at start if in the list
#define CTRL_PERIOD_MS 1u                   // checks for a new distance; computes only when one arrived
#define CTRL_STORE_PERIOD_MS 100u

Result Controller_Init(void);               // the saved list (or the presets) into the registers
Result Controller_Select(uint8_t id);       // only one in the list
Result Controller_NextId(uint8_t *id);      // the next one in the list, wrapping
Result Controller_Next(void);
Result Controller_Get(uint8_t *id);
Result Controller_IsListed(uint8_t id, bool *out);
Result HandleControlLoop(void);             // task operation
Result HandleControllerStore(void);         // task operation: saves a changed list while stopped

#endif
