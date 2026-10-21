#include "stm32f3xx_hal.h"
#include "distance_sensor.h"
#include "pwm_out.h"

// CubeMX: TIM4 CH1 (PD12) PWM
extern TIM_HandleTypeDef htim4;

// CubeMX: ADC3 IN1 (PB1): 181.5 cycles, 12 bit
extern ADC_HandleTypeDef hadc3;

// MAX7407: f_clk = 100 x corner; 50 Hz lies between the sensor's ~26 Hz update rate and the 80 Hz RC.
// The ADC samples on the same clock, so the filter's clock ripple becomes a constant offset.
#define FILTER_CORNER_HZ 50u
#define SAMPLE_HZ        (FILTER_CORNER_HZ * 100u)
#define BUF_LEN          100u               // 20 ms at 5 kHz

#define VDDA_V  3.0f                        // TODO: measure VDD (= VREF+) at the Discovery 3V pin
#define WIPER_V 0.33f                       // TODO: measure at TP15; PB1 = sensor voltage - wiper

static volatile uint16_t samples[BUF_LEN];
static PwmOut filterClock;                  // 50 % duty (MAX7407: 40-60 %); its update event triggers the ADC

bool DistanceSensor_Init(void)
{
    if (!PwmOut_Init(&filterClock, &htim4)) return false;
    PwmOut_SetFrequency(&filterClock, SAMPLE_HZ);

    // Calibrate internal ADC error
    if (HAL_ADCEx_Calibration_Start(&hadc3, ADC_SINGLE_ENDED) != HAL_OK) return false;

    // Activate DMA writing of ADC into our samples array
    if (HAL_ADC_Start_DMA(&hadc3, (uint32_t *)samples, BUF_LEN) != HAL_OK) return false;

    PwmOut_Start(&filterClock);             // clock and ADC trigger on
    return true;
}

bool DistanceSensor_ReadMm(int16_t *mm)
{
    uint32_t sum = 0;
    for (uint32_t i = 0; i < BUF_LEN; i++) sum += samples[i];

    float vSensor = (float)sum / BUF_LEN * VDDA_V / 4095.0f + WIPER_V;
    float cm = 77.0f / (vSensor + 0.05f) - 9.0f;        // TODO: calibrate on the real sensor

    bool inRange = cm >= 20.0f && cm <= 150.0f;     // below 20 cm the sensor curve folds back
    if (cm < 20.0f) cm = 20.0f;
    if (cm > 150.0f) cm = 150.0f;
    *mm = (int16_t)(cm * 10.0f + 0.5f);     // round to nearest
    return inRange;
}
