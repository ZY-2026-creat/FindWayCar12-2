#include "adc.h"

/* 读取一次 ADC1_IN0(PA0) 的值，返回 0~4095（12 位） */
uint16_t adc_getValue(void)
{
    HAL_ADC_Start(&hadc1);
    if (HAL_ADC_PollForConversion(&hadc1, 10) != HAL_OK)
    {
        HAL_ADC_Stop(&hadc1);
        return 0;
    }
    return (uint16_t)HAL_ADC_GetValue(&hadc1);
}
