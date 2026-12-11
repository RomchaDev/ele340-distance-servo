// Validators of the PC's writes: accept or reject only; the register operations act on the value.

#include "modbus_registers.h"
#include "calibration.h"
#include "linmot.h"
#include "controller.h"
#include "messages.h"

// At least 300 mm: a target closer than ~9 cm reads as 180-280 mm (fold-back), so the servo backs away.
static uint8_t validate_setpoint(uint16_t value)
{
    return (value >= 300 && value <= 1000) ? 0 : MODBUS_EX_ILLEGAL_VALUE;
}

static uint8_t validate_command(uint16_t value)
{
    return (value <= 1 || value == 3 || value == 4) ? 0 : MODBUS_EX_ILLEGAL_VALUE;
}

static bool stopped(void) { return registers[REG_STATE].value == 0; }

static uint8_t validate_controller(uint16_t value)
{
    bool listed = value >= 1u && value <= CTRL_SLOTS && (registers[REG_SETUP(value)].value & SETUP_USED);
    return listed ? 0 : MODBUS_EX_ILLEGAL_VALUE;
}

// The list only while stopped: it is saved to flash then. The selected controller cannot be deleted.
static uint8_t validate_setup_flags(uint16_t id, uint16_t value)
{
    bool deletes = !(value & SETUP_USED) && registers[REG_CONTROLLER].value == id;
    return (stopped() && value <= SETUP_FLAGS && !deletes) ? 0 : MODBUS_EX_ILLEGAL_VALUE;
}

#define FLAGS_VALIDATOR(id) static uint8_t validate_flags_##id(uint16_t v) { return validate_setup_flags(id, v); }
FLAGS_VALIDATOR(1)
FLAGS_VALIDATOR(2)
FLAGS_VALIDATOR(3)
FLAGS_VALIDATOR(4)
FLAGS_VALIDATOR(5)
_Static_assert(CTRL_SLOTS == 5u, "one flags validator per slot");
static const ModbusValidator FLAGS_VALIDATORS[CTRL_SLOTS] = {
    validate_flags_1, validate_flags_2, validate_flags_3, validate_flags_4, validate_flags_5,
};

static uint8_t validate_gain(uint16_t value)            // float halves: any bits, checked when used
{
    (void)value;
    return stopped() ? 0 : MODBUS_EX_ILLEGAL_VALUE;
}

static uint8_t validate_test_speed(uint16_t value)
{
    int16_t v = (int16_t)value;
    return (v >= -(int16_t)LINMOT_MAX_SPEED_MM_S && v <= (int16_t)LINMOT_MAX_SPEED_MM_S) ? 0 : MODBUS_EX_ILLEGAL_VALUE;
}

static uint8_t validate_stroke(uint16_t value)          // only while stopped: it moves the zero
{
    return (stopped() && value >= 50 && value <= 1000) ? 0 : MODBUS_EX_ILLEGAL_VALUE;
}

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

static uint8_t validate_curve_count(uint16_t value)
{
    return (value >= CURVE_MIN_COEFS && value <= CURVE_MAX_COEFS) ? 0 : MODBUS_EX_ILLEGAL_VALUE;
}

static uint8_t validate_curve_input(uint16_t value)
{
    return (value <= CURVE_INPUT_INVERSE) ? 0 : MODBUS_EX_ILLEGAL_VALUE;
}

// Not listed: read-only, 0. The list is set by Controller_Init.
ModbusRegister registers[REG_COUNT] = {
    [REG_SETPOINT]     = { .writable = true, .validate = validate_setpoint, .value = 500 },
    [REG_COMMAND]      = { .writable = true, .validate = validate_command },
    [REG_CONTROLLER]   = { .writable = true, .validate = validate_controller, .value = CTRL_DEFAULT },
#if defined(COMM_TEST)
    [REG_TEST_COMMAND] = { .writable = true },
#endif
    [REG_CAL_TARGET]   = { .writable = true, .validate = validate_cal_target },
    [REG_STROKE]       = { .writable = true, .validate = validate_stroke },
    [REG_CURVE_COUNT]  = { .writable = true, .validate = validate_curve_count },
    [REG_CURVE_INPUT]  = { .writable = true, .validate = validate_curve_input },
    [REG_TEST_SPEED]   = { .writable = true, .validate = validate_test_speed },
    [REG_REC_CONTROL]  = { .writable = true, .validate = validate_rec_control },
    [REG_REC_EVENT_MS] = { .value = REC_NO_EVENT },
    [REG_REC_INDEX]    = { .writable = true },
    [REG_ERRORS_LATCHED] = { .writable = true },
};

Result Registers_Init(void)
{
    for (uint16_t i = 0; i < REG_COUNT; i++)
        registers[i].address = i;
    // Float halves accept any bits: the curve is checked when stored.
    for (uint16_t r = REG_CURVE_OFFSET; r < REG_SETUPS; r++)
        registers[r].writable = true;
    for (uint16_t id = 1; id <= CTRL_SLOTS; id++)
        for (uint16_t r = REG_SETUP(id); r < REG_SETUP(id) + SETUP_REGS; r++)
            registers[r] = (ModbusRegister){ .address = r, .writable = true,
                                             .validate = r == REG_SETUP(id) ? FLAGS_VALIDATORS[id - 1u] : validate_gain };
    return RESULT(RES_OK);
}
