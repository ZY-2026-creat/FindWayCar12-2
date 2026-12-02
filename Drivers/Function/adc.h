#ifndef __ADC_H__
#define __ADC_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern ADC_HandleTypeDef hadc1;

uint16_t adc_getValue(void);

#ifdef __cplusplus
}
#endif

#endif /* __ADC_H__ */
