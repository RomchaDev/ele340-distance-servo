// Operator panel, for running without the PC (firmware README, "Operator panel"):
//   control node USER button (PA0), click: start / stop
//   sensor node USER button: click = next controller, hold 3 s = take the zero; it sends MSG_PANEL_REQUEST,
//   and shows the selected controller from MSG_PANEL_STATE, which this node sends every PANEL_STATE_PERIOD_MS.
// The e-stop is SW1 (estop.c); the status LEDs are driven by the health check.

#ifndef PANEL_H
#define PANEL_H

#include <stdbool.h>
#include "result.h"
#include "stream.h"

#define PANEL_PERIOD_MS       10u
#define PANEL_STATE_PERIOD_MS 50u

Result HandleUserButton(bool pressed);              // GPIO operation, every PANEL_PERIOD_MS
Result HandlePanelState(void);                      // task: sends MSG_PANEL_STATE to the sensor node
Result HandlePanelRequest(const StreamFrame *frame);    // MSG_PANEL_REQUEST from the sensor node

#endif
