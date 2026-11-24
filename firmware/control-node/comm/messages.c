#include <string.h>
#include "messages.h"
#include "modbus.h"
#include "modbus_registers.h"

// Signed values are stored as two's complement in the 16-bit registers.
Result Report_Distance(int16_t mm)      { return Modbus_Set(&registers[REG_DISTANCE],  (uint16_t)mm); }
Result Report_Deviation(int16_t mm)     { return Modbus_Set(&registers[REG_DEVIATION], (uint16_t)mm); }
Result Report_State(uint8_t state)      { return Modbus_Set(&registers[REG_STATE],     state); }
Result Report_Command(uint16_t command) { return Modbus_Set(&registers[REG_COMMAND],   command); }

Result Report_Voltage(uint16_t tenthMv, uint16_t sampleCount)
{
    Result r = Modbus_Set(&registers[REG_VOLTAGE], tenthMv);
    return Result_First(r, Modbus_Set(&registers[REG_SAMPLE_COUNT], sampleCount));
}

Result Report_LinMotPosition(int16_t tenthMm)    { return Modbus_Set(&registers[REG_LINMOT_POSITION], (uint16_t)tenthMm); }
Result Report_CalibrationTarget(uint16_t tenthMm) { return Modbus_Set(&registers[REG_CAL_TARGET], tenthMm); }
Result Report_TestSpeed(int16_t mmS)              { return Modbus_Set(&registers[REG_TEST_SPEED], (uint16_t)mmS); }
Result Report_SpeedCommand(int16_t mmS)           { return Modbus_Set(&registers[REG_SPEED_COMMAND], (uint16_t)mmS); }
Result Read_SpeedCommand(int16_t *mmS)            { *mmS = (int16_t)registers[REG_SPEED_COMMAND].value; return RESULT(RES_OK); }

// Floats in two registers, high word first (IEEE 754 single precision).
static void set_float(int reg, float f)
{
    uint32_t u;
    memcpy(&u, &f, sizeof u);
    Modbus_Set(&registers[reg], (uint16_t)(u >> 16));
    Modbus_Set(&registers[reg + 1], (uint16_t)(u & 0xFFFFu));
}

static float get_float(int reg)
{
    uint32_t u = ((uint32_t)registers[reg].value << 16) | registers[reg + 1].value;
    float f;
    memcpy(&f, &u, sizeof f);
    return f;
}

Result Report_Curve(const Curve *c)
{
    Modbus_Set(&registers[REG_CURVE_COUNT], c->count);
    Modbus_Set(&registers[REG_CURVE_INPUT], c->input);
    set_float(REG_CURVE_OFFSET, c->offset);
    set_float(REG_CURVE_SCALE, c->scale);
    for (uint16_t i = 0; i < CURVE_MAX_COEFS; i++)
        set_float(REG_CURVE_COEF + 2 * i, i < c->count ? c->coef[i] : 0.0f);
    return RESULT(RES_OK);
}

Result Read_PidGains(PidGains *out)
{
    out->kp = get_float(REG_PID_KP);
    out->ti = get_float(REG_PID_TI);
    out->td = get_float(REG_PID_TD);
    out->tf = get_float(REG_PID_TF);
    out->sigmaA = get_float(REG_KALMAN_SIGMA_A);
    return RESULT(RES_OK);
}

Result Read_Curve(uint16_t count, Curve *out)
{
    out->count = count;
    out->input = registers[REG_CURVE_INPUT].value;
    out->offset = get_float(REG_CURVE_OFFSET);
    out->scale = get_float(REG_CURVE_SCALE);
    for (uint16_t i = 0; i < CURVE_MAX_COEFS; i++)
        out->coef[i] = get_float(REG_CURVE_COEF + 2 * i);
    return RESULT(RES_OK);
}

Result Report_Acceleration(const Acceleration *a)
{
    Result r = Modbus_Set(&registers[REG_ACCEL_X], (uint16_t)a->x);
    r = Result_First(r, Modbus_Set(&registers[REG_ACCEL_Y], (uint16_t)a->y));
    return Result_First(r, Modbus_Set(&registers[REG_ACCEL_Z], (uint16_t)a->z));
}
