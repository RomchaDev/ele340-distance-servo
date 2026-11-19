// Modbus register map of the control node, with the rules for values written by the PC.

#include "modbus_registers.h"
#include "calibration.h"
#include "linmot.h"

// Validators: run before a write from the PC is stored and answered. Only accept or reject;
// acting on the value is done by the Modbus register operations (app_handlers.c).

// The curve is valid 180-1150 mm, and a target closer than about 9 cm (sensor fold-back) reads as
// 180-280 mm: with a setpoint of at least 300 mm the controller backs away from a too-close target.
static uint8_t validate_setpoint(uint16_t value)
{
    return (value >= 300 && value <= 1000) ? 0 : MODBUS_EX_ILLEGAL_VALUE;
}

static uint8_t validate_command(uint16_t value)
{
    return (value <= 1 || value == 3 || value == 4) ? 0 : MODBUS_EX_ILLEGAL_VALUE;   // stop, start, calibrate, open loop
}

static uint8_t validate_test_speed(uint16_t value)
{
    int16_t v = (int16_t)value;
    return (v >= -(int16_t)LINMOT_MAX_SPEED_MM_S && v <= (int16_t)LINMOT_MAX_SPEED_MM_S) ? 0 : MODBUS_EX_ILLEGAL_VALUE;
}

static uint8_t validate_controller(uint16_t value)
{
    return (value <= 2) ? 0 : MODBUS_EX_ILLEGAL_VALUE;                      // 0 linear, 1 linearised, 2 Kalman
}

// Writing the stroke sets the LinMot's zero (HandleStroke): only while stopped.
static uint8_t validate_stroke(uint16_t value)
{
    bool stopped = registers[REG_STATE].value == 0;
    return (stopped && value >= 50 && value <= 1000) ? 0 : MODBUS_EX_ILLEGAL_VALUE;   // [mm]; PS01-23x80F: 290-720 mm
}

// Inside 0 .. stroke - margin; the stroke is written before the targets.
static uint8_t validate_cal_target(uint16_t value)
{
    uint16_t stroke = registers[REG_STROKE].value;
    uint32_t max = (stroke > CAL_END_MARGIN_MM) ? 10u * (stroke - CAL_END_MARGIN_MM) : 0u;
    return (value <= max) ? 0 : MODBUS_EX_ILLEGAL_VALUE;
}

static uint8_t validate_rec_control(uint16_t value)
{
    return (value <= 1) ? 0 : MODBUS_EX_ILLEGAL_VALUE;
}

static uint8_t validate_rec_index(uint16_t value)
{
    return (value < REC_CAPACITY) ? 0 : MODBUS_EX_ILLEGAL_VALUE;
}

static uint8_t validate_curve_count(uint16_t value)
{
    return (value >= CURVE_MIN_COEFS && value <= CURVE_MAX_COEFS) ? 0 : MODBUS_EX_ILLEGAL_VALUE;
}

static uint8_t validate_curve_input(uint16_t value)
{
    return (value <= CURVE_INPUT_INVERSE) ? 0 : MODBUS_EX_ILLEGAL_VALUE;
}

// Registers not listed are read-only and start at 0.
ModbusRegister registers[REG_COUNT] = {
    [REG_SETPOINT]     = { .writable = true, .validate = validate_setpoint, .value = 500 },
    [REG_COMMAND]      = { .writable = true, .validate = validate_command },
    [REG_CONTROLLER]   = { .writable = true, .validate = validate_controller },
    [REG_TEST_COMMAND] = { .writable = true },                                            // every value accepted
    [REG_CAL_TARGET]   = { .writable = true, .validate = validate_cal_target },
    [REG_STROKE]       = { .writable = true, .validate = validate_stroke },
    [REG_CURVE_COUNT]  = { .writable = true, .validate = validate_curve_count },
    [REG_CURVE_INPUT]  = { .writable = true, .validate = validate_curve_input },
    // PID defaults, IEEE 754 high word first: SIMC from the step test of 2026-11-19 (K 1.017, dead time
    // 66.6 ms with margin), docs/control-tuning-procedure.md: Kp 7.38 1/s, Ti 0.533 s, Td 0, Tf 0.05 s
    [REG_PID_KP]       = { .value = 0x40EC }, [REG_PID_KP + 1] = { .value = 0x28F6 },
    [REG_PID_TI]       = { .value = 0x3F08 }, [REG_PID_TI + 1] = { .value = 0x72B0 },
    [REG_PID_TF]       = { .value = 0x3D4C }, [REG_PID_TF + 1] = { .value = 0xCCCD },
    [REG_TEST_SPEED]   = { .writable = true, .validate = validate_test_speed },
    [REG_REC_CONTROL]  = { .writable = true, .validate = validate_rec_control },
    [REG_REC_EVENT_MS] = { .value = REC_NO_EVENT },
    [REG_REC_INDEX]    = { .writable = true, .validate = validate_rec_index },
};

Result Registers_Init(void)
{
    for (uint16_t i = 0; i < REG_COUNT; i++)
        registers[i].address = i;
    // Float halves: every bit pattern accepted; the curve is checked when stored, the gains when used.
    for (uint16_t r = REG_CURVE_OFFSET; r < REG_PID_KP; r++)
        registers[r].writable = true;
    for (uint16_t r = REG_PID_KP; r < REG_RESERVED; r++)
        registers[r].writable = true;
    return RESULT(RES_OK);
}
