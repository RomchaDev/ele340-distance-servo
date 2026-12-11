#include <math.h>
#include <stddef.h>
#include <string.h>
#include "curve.h"
#include "crc16.h"
#include "flash_page.h"

#define MAGIC      0xCA1B0001u              // record layout version 1

typedef struct {
    uint32_t magic;
    Curve curve;
    uint16_t crc;                           // CRC-16 of everything before it
    uint16_t pad;                           // keeps the size a multiple of 4
} Record;

static Curve active;                        // count = 0: no curve

static bool is_valid(const Curve *c)
{
    if (c->count < CURVE_MIN_COEFS || c->count > CURVE_MAX_COEFS) return false;
    if (c->input > CURVE_INPUT_INVERSE) return false;
    if (!isfinite(c->offset) || !isfinite(c->scale) || c->scale == 0.0f) return false;
    for (uint16_t i = 0; i < c->count; i++)
        if (!isfinite(c->coef[i])) return false;
    return true;
}

static uint16_t record_crc(const Record *r)
{
    uint16_t crc;
    Crc16((const uint8_t *)r, (uint16_t)offsetof(Record, crc), &crc);
    return crc;
}

Result Curve_Init(void)
{
    const Record *stored = (const Record *)FLASH_PAGE_CURVE;
    if (stored->magic == MAGIC && stored->crc == record_crc(stored) && is_valid(&stored->curve))
        active = stored->curve;
    else
        memset(&active, 0, sizeof active);  // erased page (all 0xFF) or old layout: not calibrated
    return RESULT(RES_OK);
}

Result Curve_IsValid(bool *out) { *out = active.count != 0; return RESULT(RES_OK); }
Result Curve_Get(Curve *out)    { *out = active;            return RESULT(RES_OK); }

Result Curve_Store(const Curve *c)
{
    if (!is_valid(c)) return RESULT(RES_ERR_KIND);
    Record r;
    memset(&r, 0, sizeof r);                // unused coefficients and padding stored as 0
    r.magic = MAGIC;
    r.curve = *c;
    r.crc = record_crc(&r);
    Result w = FlashPage_Write(FLASH_PAGE_CURVE, &r, sizeof r);
    if (w.code != RES_OK) return w;
    active = *c;
    return RESULT(RES_OK);
}

Result Curve_Convert(float volts, float *mm)
{
    if (active.count == 0) return RESULT(RES_NO_DATA);
    if (active.input == CURVE_INPUT_INVERSE && volts <= 0.0f) return RESULT(RES_NO_DATA);
    float u = (active.input == CURVE_INPUT_INVERSE) ? 1.0f / volts : volts;
    float x = (u - active.offset) / active.scale;
    float d = active.coef[active.count - 1];
    for (int i = (int)active.count - 2; i >= 0; i--)        // Horner: one multiply-add per coefficient
        d = d * x + active.coef[i];
    if (!isfinite(d)) return RESULT(RES_NO_DATA);
    *mm = d;
    return RESULT(RES_OK);
}
