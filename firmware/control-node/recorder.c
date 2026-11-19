#include <stdbool.h>
#include "stm32f3xx_hal.h"
#include "recorder.h"
#include "modbus.h"
#include "modbus_registers.h"

static uint16_t samples[REC_CAPACITY][REC_VALUES];   // ring: sample n is at n % REC_CAPACITY
static uint32_t count;                      // samples since the start; the PC sees the low 16 bits
static bool recording;
static uint32_t startTick;

static Result show_state(void)
{
    Result r = Modbus_Set(&registers[REG_REC_CONTROL], recording ? 1u : 0u);
    return Result_First(r, Modbus_Set(&registers[REG_REC_COUNT], (uint16_t)count));
}

// Records until the PC stops it; the PC reads the samples while the ring still holds them (the last 8 s).
Result Recorder_Add(int16_t distanceTenthMm, uint16_t voltageTenthMv, int16_t linmotTenthMm, int16_t speedMmS)
{
    if (!recording) return RESULT(RES_OK);
    uint16_t *s = samples[count % REC_CAPACITY];
    s[0] = (uint16_t)(HAL_GetTick() - startTick);
    s[1] = (uint16_t)distanceTenthMm;
    s[2] = voltageTenthMv;
    s[3] = (uint16_t)linmotTenthMm;
    s[4] = (uint16_t)speedMmS;
    count++;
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

// `first` is a sample number in the PC's 16-bit count. A sample not recorded yet, or already overwritten
// (older than the last REC_CAPACITY), reads as REC_NO_SAMPLE in its time and 0 otherwise.
Result HandleRecIndex(uint16_t first)
{
    for (uint16_t i = 0; i < REC_WINDOW_SAMPLES; i++) {
        uint16_t age = (uint16_t)((uint16_t)count - (uint16_t)(first + i));   // 1 = the newest sample
        bool available = age >= 1u && age <= REC_CAPACITY && age <= count;
        uint32_t slot = available ? (count - age) % REC_CAPACITY : 0u;
        for (uint16_t v = 0; v < REC_VALUES; v++) {
            uint16_t x = available ? samples[slot][v] : (v == 0 ? REC_NO_SAMPLE : 0u);
            Modbus_Set(&registers[REG_REC_WINDOW + REC_VALUES * i + v], x);
        }
    }
    return RESULT(RES_OK);
}
