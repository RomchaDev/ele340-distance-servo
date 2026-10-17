// Distance: Sharp GP2Y0A02YK0F -> ELE340_GRSN (MAX7407 low-pass, LT1789) -> ADC3_IN1 on PB1.
// The MAX7407 needs a clock (TIM4_CH1 on PD12); the same timer triggers the ADC.

#ifndef DISTANCE_SENSOR_H
#define DISTANCE_SENSOR_H

#include <stdbool.h>
#include <stdint.h>

bool DistanceSensor_Init(void);             // after the MX_..._Init calls: filter clock, ADC with DMA
bool DistanceSensor_ReadMm(int16_t *mm);    // average of the last 20 ms; false if outside 20-150 cm (then clamped)

#endif
