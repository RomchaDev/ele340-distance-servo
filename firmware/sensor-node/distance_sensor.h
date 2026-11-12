// Distance: Sharp GP2Y0A02YK0F -> ELE340_GRSN (MAX7407 low-pass, LT1789) -> ADC3_IN1 on PB1.
// The MAX7407 needs a clock (TIM4_CH1 on PD12); the same timer triggers the ADC.

#ifndef DISTANCE_SENSOR_H
#define DISTANCE_SENSOR_H

#include <stdbool.h>
#include <stdint.h>
#include "result.h"

Result DistanceSensor_Init(void);           // after the MX_..._Init calls: filter clock, ADC with DMA
Result DistanceSensor_ReadVoltage(uint16_t *tenthMv);   // newest sample at PB1 [0.1 mV]

#endif
