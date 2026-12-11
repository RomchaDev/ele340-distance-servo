// Operator panel on the sensor node (firmware README, "Operator panel"): the USER button (PA0) asks the
// control node for the next controller (click) or to take the zero (hold 3 s), and the LEDs show the
// selected controller and whether the control node's panel state arrives.

#ifndef PANEL_H
#define PANEL_H

#include <stdbool.h>
#include "result.h"
#include "stream.h"

#define PANEL_PERIOD_MS 10u

Result Panel_Init(void);
Result HandleUserButton(bool pressed);              // GPIO operation, every PANEL_PERIOD_MS; also drives the LEDs
Result HandlePanelState(const StreamFrame *frame);  // MSG_PANEL_STATE from the control node

#endif
