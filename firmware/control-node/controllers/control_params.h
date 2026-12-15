// Plant and sensor values shared by the controllers (docs/control-tuning-procedure.md).

#ifndef CONTROL_PARAMS_H
#define CONTROL_PARAMS_H

#include "kalman2_filter.h"

#define CTRL_TS_S     0.010f                // one distance every 10 ms
#define PLANT_K       1.00f                 // distance change per mm of LinMot travel (step series FT2, 400-1000 mm)
#define PLANT_TAU_S   (KALMAN2_DELAY_SAMPLES * CTRL_TS_S)   // dead time, 70 ms

// The sensor holds a level until the distance has changed by about this much [mm].
static inline float SensorStepMm(float d) { return 6.0f * (d / 450.0f) * (d / 450.0f); }

static inline float Limit(float x, float m) { return (x > m) ? m : (x < -m) ? -m : x; }

static inline float Deadband(float x, float d) { return (x > d) ? x - d : (x < -d) ? x + d : 0.0f; }

#endif
