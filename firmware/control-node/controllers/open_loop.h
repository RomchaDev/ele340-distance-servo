// Open-loop test mode (command 4): the LinMot runs at the speed the PC writes to REG_TEST_SPEED, with
// no controller, so the PC can record the step response of the plant (speed command -> distance).

#ifndef OPEN_LOOP_H
#define OPEN_LOOP_H

#include "result.h"

#define OPEN_LOOP_PERIOD_MS 1u              // the PC sees the LinMot position and the speed at 1 ms resolution

Result HandleOpenLoop(void);                // task operation; RES_ERR_LINK if the PC link was lost

#endif
