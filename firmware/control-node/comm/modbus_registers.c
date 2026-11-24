// Modbus register map of the control node, with the rules for values written by the PC.

#include "modbus_registers.h"
#include "calibration.h"

// Validators: run before a write from the PC is stored and answered. Only accept or reject;
// acting on the value is done by the Modbus register operations (app_handlers.c).

static uint8_t validate_setpoint(uint16_t value)
{
    return (value >= 200 && value <= 1500) ? 0 : MODBUS_EX_ILLEGAL_VALUE;   // sensor's valid range 20-150 cm; TODO setpoint range
}

static uint8_t validate_command(uint16_t value)
{
    return (value <= 1 || value == 3) ? 0 : MODBUS_EX_ILLEGAL_VALUE;        // 0 = stop, 1 = start, 3 = calibrate
}

static uint8_t validate_controller(uint16_t value)
{
    return (value <= 2) ? 0 : MODBUS_EX_ILLEGAL_VALUE;                      // 0 PID, 1 linearised (as 0), 2 PID + Kalman
}

static uint8_t validate_test_speed(uint16_t value)
{
    int16_t v = (int16_t)value;
    return (v >= -200 && v <= 200) ? 0 : MODBUS_EX_ILLEGAL_VALUE;          // [mm/s], LINMOT_MAX_SPEED_MM_S
}

static uint8_t validate_stroke(uint16_t value)
{
    return (value >= 50 && value <= 1000) ? 0 : MODBUS_EX_ILLEGAL_VALUE;    // [mm]; the PS01-23x80F: 290-720 mm
}

// Inside 0 .. stroke - margin; the stroke is written before the targets.
static uint8_t validate_cal_target(uint16_t value)
{
    uint16_t stroke = registers[REG_STROKE].value;
    uint32_t max = (stroke > CAL_END_MARGIN_MM) ? 10u * (stroke - CAL_END_MARGIN_MM) : 0u;
    return (value <= max) ? 0 : MODBUS_EX_ILLEGAL_VALUE;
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
    [REG_SETPOINT]     = { .writable = true, .validate = validate_setpoint, .value = 500 },   // TODO default setpoint
    [REG_COMMAND]      = { .writable = true, .validate = validate_command },
    [REG_CONTROLLER]   = { .writable = true, .validate = validate_controller },
    [REG_TEST_COMMAND] = { .writable = true },                                            // every value accepted
    [REG_CAL_TARGET]   = { .writable = true, .validate = validate_cal_target },
    [REG_STROKE]       = { .writable = true, .validate = validate_stroke },
    [REG_CURVE_COUNT]  = { .writable = true, .validate = validate_curve_count },
    [REG_CURVE_INPUT]  = { .writable = true, .validate = validate_curve_input },
    // Floats, high word first: Kp = 1.0, Ti = 0, Td = 0, Tf = 0.05, b = 1.0, Kalman sigmaA = 1000 mm/s^2 (KALMAN2_SIGMA_A_DEFAULT)
    [REG_PID_KP]       = { .value = 0x3F80 },
    [REG_PID_TF]       = { .value = 0x3D4C }, [REG_PID_TF + 1] = { .value = 0xCCCD },
    [REG_PID_B]        = { .value = 0x3F80 },
    [REG_TEST_SPEED]   = { .writable = true, .validate = validate_test_speed },
    [REG_KALMAN_SIGMA_A]     = { .value = 0x447A },
};

Result Registers_Init(void)
{
    for (uint16_t i = 0; i < REG_COUNT; i++)
        registers[i].address = i;
    // Float halves: every bit pattern accepted; the curve is checked when stored, the PID and Kalman
    // parameters are sanitised when used.
    for (uint16_t r = REG_CURVE_OFFSET; r < REG_TEST_SPEED; r++)
        registers[r].writable = true;
    registers[REG_KALMAN_SIGMA_A].writable = true;
    registers[REG_KALMAN_SIGMA_A + 1].writable = true;
    return RESULT(RES_OK);
}
