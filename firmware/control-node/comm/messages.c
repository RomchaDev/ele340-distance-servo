#include "messages.h"
#include "modbus.h"
#include "modbus_registers.h"

// Signed values are stored as two's complement in the 16-bit registers.
void Report_Distance(int16_t mm)        { Modbus_Set(&registers[REG_DISTANCE],  (uint16_t)mm); }
void Report_Deviation(int16_t mm)       { Modbus_Set(&registers[REG_DEVIATION], (uint16_t)mm); }
void Report_State(uint8_t state)        { Modbus_Set(&registers[REG_STATE],     state); }
void Report_Command(uint16_t command)   { Modbus_Set(&registers[REG_COMMAND],   command); }
