// Calibration curve of the distance sensor: sensor voltage -> distance, a polynomial fitted by the
// PC. Stored in flash (flash_page.h), so it survives a power cycle; the PC keeps a copy in a file.

#ifndef CURVE_H
#define CURVE_H

#include <stdbool.h>
#include <stdint.h>
#include "result.h"

#define CURVE_MAX_COEFS 11u                 // polynomial degree 2 to 10
#define CURVE_MIN_COEFS 3u

#define CURVE_INPUT_VOLTAGE 0u              // u = voltage [V]
#define CURVE_INPUT_INVERSE 1u              // u = 1 / voltage [1/V]

// x = (u - offset) / scale keeps x near -1..1, so a high degree stays accurate in float.
// distance [mm] = coef[0] + coef[1] x + ... + coef[count - 1] x^(count - 1)
typedef struct {
    uint16_t count;                         // coefficients in use; 0 = no curve
    uint16_t input;                         // CURVE_INPUT_...
    float offset, scale;
    float coef[CURVE_MAX_COEFS];
} Curve;

Result Curve_Init(void);                    // loads the stored curve; none stored is not an error
Result Curve_IsValid(bool *out);            // a curve is loaded
Result Curve_Get(Curve *out);               // count = 0 if none
// Checks the curve, writes it to flash and uses it: RES_ERR_KIND if invalid, RES_ERR_HW if the
// flash write failed. Blocks the CPU for about 20-40 ms (page erase): only while the LinMot stands.
Result Curve_Store(const Curve *c);
Result Curve_Convert(float volts, float *mm);   // RES_NO_DATA without a curve or without a finite result

#endif
