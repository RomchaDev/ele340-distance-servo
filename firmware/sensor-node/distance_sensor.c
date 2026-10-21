#include "stm32f3xx_hal.h"
#include "distance_sensor.h"

// CubeMX: TIM4 CH1 (PD12) PWM, TRGO = update. ADC3 IN1 (PB1): 12 bit, 181.5 cycles, trigger TIM4 TRGO
// rising, DMA2 channel 5 circular, half word, DMA continuous requests on.
extern TIM_HandleTypeDef htim4;
extern ADC_HandleTypeDef hadc3;

// MAX7407: f_clk = 100 x corner; 50 Hz lies between the sensor's ~26 Hz update rate and the 80 Hz RC.
// The ADC samples on the same clock, so the filter's clock ripple becomes a constant offset.
#define FILTER_CORNER_HZ 50u
#define SAMPLE_HZ        (FILTER_CORNER_HZ * 100u)
#define BUF_LEN          100u               // 20 ms at 5 kHz

#define VDDA_V  3.0f                        // TODO: measure VDD (= VREF+) at the Discovery 3V pin
#define WIPER_V 0.33f                       // TODO: measure at TP15; PB1 = sensor voltage - wiper

static volatile uint16_t samples[BUF_LEN];

static uint32_t timer_clock(void)           // APB1 timers run at 2 x PCLK1 if APB1 is divided
{
    uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();

    // APB1 prescaler == 1 => timer freq = APB1 freq = 72MHz, otherwise it is APB1 freq * 2
    return ((RCC->CFGR & RCC_CFGR_PPRE1) == RCC_CFGR_PPRE1_DIV1) ? pclk1 : 2u * pclk1;
}

bool DistanceSensor_Init(void)
{
    TIM_TypeDef *t = htim4.Instance;
    uint32_t ticks = timer_clock() / SAMPLE_HZ;      // 72 MHz / 5 kHz = 14400: fits the 16-bit TIM4
    t->PSC = 0;
    t->ARR = ticks - 1u;
    t->CCR1 = ticks / 2u;                   // 50 % duty (MAX7407: 40-60 %)
    t->EGR = TIM_EGR_UG;                    // Event Gen reg - update settings now

    // Calibrate internal ADC error
    if (HAL_ADCEx_Calibration_Start(&hadc3, ADC_SINGLE_ENDED) != HAL_OK) return false;

    // Activate DMA writing of ADC into our samples array
    if (HAL_ADC_Start_DMA(&hadc3, (uint32_t *)samples, BUF_LEN) != HAL_OK) return false;

    // CH1 output enable on PD12 (CCER), then start counter (CR1)
    return HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1) == HAL_OK;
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
