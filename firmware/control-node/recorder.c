#include <stdbool.h>
#include "stm32f3xx_hal.h"
#include "recorder.h"
#include "modbus.h"
#include "modbus_registers.h"

static uint16_t samples[REC_CAPACITY][REC_VALUES];
static uint16_t count;
static bool recording;
static uint32_t startTick;

static Result show_state(void)
{
    Result r = Modbus_Set(&registers[REG_REC_CONTROL], recording ? 1u : 0u);
    return Result_First(r, Modbus_Set(&registers[REG_REC_COUNT], count));
}

Result Recorder_Add(int16_t distanceTenthMm, uint16_t voltageTenthMv, int16_t linmotTenthMm, int16_t speedMmS)
{
    if (!recording) return RESULT(RES_OK);
    uint16_t *s = samples[count];
    s[0] = (uint16_t)(HAL_GetTick() - startTick);
    s[1] = (uint16_t)distanceTenthMm;
    s[2] = voltageTenthMv;
    s[3] = (uint16_t)linmotTenthMm;
    s[4] = (uint16_t)speedMmS;
    if (++count == REC_CAPACITY) recording = false;     // full: stops by itself
    return show_state();
}

Result Recorder_MarkEvent(void)
{
    if (!recording) return RESULT(RES_OK);
    return Modbus_Set(&registers[REG_REC_EVENT_MS], (uint16_t)(HAL_GetTick() - startTick));
}

Result HandleRecControl(uint16_t value)
{
    if (value == 1u) {
        count = 0;
        startTick = HAL_GetTick();
        recording = true;
        Modbus_Set(&registers[REG_REC_EVENT_MS], REC_NO_EVENT);
    } else {
        recording = false;
    }
    return show_state();
}

// Samples past the end read as 0.
Result HandleRecIndex(uint16_t first)
{
    for (uint16_t i = 0; i < REC_WINDOW_SAMPLES; i++) {
        uint16_t n = first + i;
        for (uint16_t v = 0; v < REC_VALUES; v++)
            Modbus_Set(&registers[REG_REC_WINDOW + REC_VALUES * i + v], n < count ? samples[n][v] : 0u);
    }
    return RESULT(RES_OK);
}
