// Accelerometer of the LSM303DLHC on the STM32F3Discovery (I2C1, PB6 SCL, PB7 SDA).

#ifndef ACCELEROMETER_H
#define ACCELEROMETER_H

#include <stdbool.h>
#include "result.h"
#include "stream_messages.h"

Result Accelerometer_Init(void);            // after MX_I2C1_Init; RES_ERR_HW on an I2C error
Result Accelerometer_Read(Acceleration *a); // blocking I2C read (~1 ms); RES_ERR_HW on an I2C error

#endif
