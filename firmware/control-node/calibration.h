// Calibration mode (command 3): the PC app drives the sweep, this moves the LinMot to the target
// position the PC writes. Also reports the LinMot position in every mode.

#ifndef CALIBRATION_H
#define CALIBRATION_H

#include "result.h"

#define CALIBRATION_PERIOD_MS 5u
#define CAL_END_MARGIN_MM     5u            // the LinMot stays this far from the end of the stroke

Result HandleCalibration(void);             // task operation; RES_ERR_LINK if the PC link was lost

#endif
