#include "stm32f3xx_hal.h"
#include "accelerometer.h"

extern I2C_HandleTypeDef hi2c1;

// Registers from the ST LSM303DLHC datasheet, DocID018771 Rev 2.
#define ADDR        (0x19u << 1)            // accelerometer, 7-bit address 0x19
#define CTRL_REG1_A 0x20u
#define CTRL_REG4_A 0x23u
#define OUT_X_L_A   0x28u
#define AUTO_INC    0x80u                   // register address bit 7: read several registers in a row
#define TIMEOUT_MS  2u

static bool write_reg(uint8_t reg, uint8_t value)
{
    return HAL_I2C_Mem_Write(&hi2c1, ADDR, reg, I2C_MEMADD_SIZE_8BIT, &value, 1, TIMEOUT_MS) == HAL_OK;
}

Result Accelerometer_Init(void)
{
    bool ok = write_reg(CTRL_REG1_A, 0x67u)     // 200 Hz, normal mode, X/Y/Z on
           && write_reg(CTRL_REG4_A, 0x08u);    // +-2 g, high resolution: 1 mg per LSB, low byte first
    return ok ? RESULT(RES_OK) : RESULT(RES_ERR_HW);
}

Result Accelerometer_Read(Acceleration *a)
{
    uint8_t b[6];
    if (HAL_I2C_Mem_Read(&hi2c1, ADDR, OUT_X_L_A | AUTO_INC, I2C_MEMADD_SIZE_8BIT, b, 6, TIMEOUT_MS) != HAL_OK)
        return RESULT(RES_ERR_HW);

    // 12-bit values, left-justified in 16 bits: / 16 gives mg.
    a->x = (int16_t)((int16_t)(b[1] << 8 | b[0]) / 16);
    a->y = (int16_t)((int16_t)(b[3] << 8 | b[2]) / 16);
    a->z = (int16_t)((int16_t)(b[5] << 8 | b[4]) / 16);
    return RESULT(RES_OK);
}
