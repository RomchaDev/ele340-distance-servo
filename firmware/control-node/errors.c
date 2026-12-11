#include "errors.h"
#include "modbus_registers.h"

static uint16_t active;
static uint16_t latched;                    // the register holds what the PC wrote until HandleErrorsClear runs

static Result publish(void)
{
    Result r = Modbus_Set(&registers[REG_ERRORS], active);
    return Result_First(r, Modbus_Set(&registers[REG_ERRORS_LATCHED], latched));
}

Result Errors_Set(uint16_t bits, bool on)
{
    uint16_t was = active;
    active = on ? (uint16_t)(active | bits) : (uint16_t)(active & ~bits);
    if (on) latched |= (uint16_t)(bits & ~ERR_SETUP);
    return (active != was || on) ? publish() : RESULT(RES_OK);
}

Result Errors_Latch(uint16_t bits)
{
    latched |= bits;
    return publish();
}

Result Errors_Active(uint16_t *out)
{
    *out = active;
    return RESULT(RES_OK);
}

// Still active bits stay latched: they are latched again at once.
Result HandleErrorsClear(uint16_t value)
{
    latched = (uint16_t)((latched & ~value) | (active & ~ERR_SETUP));
    return publish();
}
