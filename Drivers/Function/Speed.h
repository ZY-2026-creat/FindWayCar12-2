#ifndef __SPEED_H
#define __SPEED_H

#include <stdint.h>
#include "main.h"
#include "stm32f1xx_hal.h"
#include <stdbool.h>
#include <math.h>


#define Encoder_CPR 1456.0f
#define SPEED_DT_MS 10.0f
#define SPEED_MAX_MS 20
extern volatile uint32_t speed_period_l;
extern volatile uint32_t speed_period_r;
extern volatile uint32_t speed_last_l;
extern volatile uint32_t speed_last_r;
extern volatile uint32_t speed_tick_l;
extern volatile uint32_t speed_tick_r;

extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim1;
extern UART_HandleTypeDef huart1;

typedef struct{
	float rmp_l;
	float rmp_r;
	int8_t dir_l;
	int8_t dir_r;
	uint32_t tick_ms;
}SpeedData;

extern volatile SpeedData speedData;

void Speed_Init(void);
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim);
bool Speed_Judge(SpeedData *out);
void Speed_Printf(void);

#endif
