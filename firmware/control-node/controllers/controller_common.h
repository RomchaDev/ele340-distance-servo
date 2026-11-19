// What all controller variants share: when they may run, their parameters from the registers, the
// PID state and the speed output. A variant only decides which distance the PID gets.
// The PID state is shared: only one variant runs at a time, so switching variants while running
// continues with the same integral and history (no jump; only the measurement source changes).

#ifndef CONTROLLER_COMMON_H
#define CONTROLLER_COMMON_H

#include <stdbool.h>
#include "result.h"

#define CONTROLLER_PERIOD_MS 1u             // each run checks for a new distance; the PID runs once per distance

// Call on every run of a controller operation. Stopped, e-stop or distance timeout: PID reset
// (the next start is bumpless) and speed 0. Otherwise, with a new sample: PID on y [mm], speed command.
Result Controller_Step(bool isNewSample, float y);

#endif
