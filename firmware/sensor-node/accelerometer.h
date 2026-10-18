// Accelerometer of the LSM303DLHC on the STM32F3Discovery (I2C1, PB6 SCL, PB7 SDA).

#ifndef ACCELEROMETER_H
#define ACCELEROMETER_H

#include <stdbool.h>
#include "stream_messages.h"

bool Accelerometer_Init(void);              // after MX_I2C1_Init
bool Accelerometer_Read(Acceleration *a);   // blocking I2C read (~1 ms); false on an I2C error

#endif
