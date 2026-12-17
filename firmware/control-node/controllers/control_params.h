// Plant and sensor values shared by the controllers (docs/control-tuning-procedure.md).

#ifndef CONTROL_PARAMS_H
#define CONTROL_PARAMS_H

#include "kalman2_filter.h"

#define CTRL_TS_S     0.010f                // one distance every 10 ms
#define PLANT_K       1.00f                 // distance change per mm of LinMot travel (step series FT2, 400-1000 mm)
// Age of the distance reading assumed by the Kalman filter, the Smith predictor and the target prediction:
// 48 ms delay after the step pulses (step tests) + ~19 ms mean age of the sensor's held output, rounded to
// 7 samples = 70 ms. Measured with the final curve (FT2): 37-65 ms up to 70 cm, ~100-110 ms at 90-100 cm.
#define PLANT_TAU_S   (KALMAN2_DELAY_SAMPLES * CTRL_TS_S)   // 70 ms

// The sensor holds a level until the distance has changed by about this much [mm]: 6 mm at 450 mm, growing
// with the square of the distance (~11 mm at 600 mm, ~24 mm at 900 mm). Sets the deadband (half a step).
static inline float SensorStepMm(float d) { return 6.0f * (d / 450.0f) * (d / 450.0f); }

static inline float Limit(float x, float m) { return (x > m) ? m : (x < -m) ? -m : x; }

static inline float Deadband(float x, float d) { return (x > d) ? x - d : (x < -d) ? x + d : 0.0f; }

#endif
