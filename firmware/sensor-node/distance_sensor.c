#include "stm32f3xx_hal.h"
#include "distance_sensor.h"
#include "pwm_out.h"

// CubeMX: TIM4 CH1 (PD12) PWM
extern TIM_HandleTypeDef htim4;

// CubeMX: ADC3 IN1 (PB1): 181.5 cycles, 12 bit
extern ADC_HandleTypeDef hadc3;

// MAX7407: f_clk = 100 x corner. 40 Hz passes the sensor's steps (up to 1 / 28 ms = 36 Hz) and damps
// about 60 dB from 48 Hz (transition ratio 1.2): mains hum and everything above half the 100 Hz send
// rate is gone. The ADC samples on the same clock, so the filter's clock ripple becomes a constant
// offset.
#define FILTER_CORNER_HZ 40u
#define SAMPLE_HZ        (FILTER_CORNER_HZ * 100u)

#define VDDA_V  3.0f                        // assumed, not measured; a scale error here only shifts the reported
                                            // voltage, and the calibration curve is fitted to that same voltage

static volatile uint16_t sample;            // the newest conversion, written by the DMA
static PwmOut filterClock;                  // 50 % duty (MAX7407: 40-60 %); its update event triggers the ADC

Result DistanceSensor_Init(void)
{
    Result r = PwmOut_Init(&filterClock, &htim4);
    if (r.code != RES_OK) return r;
    PwmOut_SetFrequency(&filterClock, SAMPLE_HZ);

    // Calibrate internal ADC error
    if (HAL_ADCEx_Calibration_Start(&hadc3, ADC_SINGLE_ENDED) != HAL_OK) return RESULT(RES_ERR_HW);

    // The DMA writes every conversion into `sample` (circular, one element). The value is only read
    // when it is sent, so the DMA interrupts would just cost time at 4 kHz.
    if (HAL_ADC_Start_DMA(&hadc3, (uint32_t *)&sample, 1) != HAL_OK) return RESULT(RES_ERR_HW);
    __HAL_DMA_DISABLE_IT(hadc3.DMA_Handle, DMA_IT_TC | DMA_IT_HT);

    return PwmOut_Start(&filterClock);      // clock and ADC trigger on
}

// PB1 = sensor voltage - RP1 wiper (LT1789, gain 1). The control node's calibrated curve maps this
// voltage to the distance, so the wiper offset needs no correction here. No averaging: the sensor's
// own noise changes only with its output (every 28-48 ms), so averaging the samples in between would
// only add delay; the controller filters across sensor updates.
Result DistanceSensor_ReadVoltage(uint16_t *tenthMv)
{
    float v = (float)sample * VDDA_V / 4095.0f;
    *tenthMv = (uint16_t)(v * 10000.0f + 0.5f);   // round to nearest; at most 30000 at VDDA
    return RESULT(RES_OK);
}
