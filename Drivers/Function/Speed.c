#include "Speed.h"
#include "UART.h"
#include "PID.h"

volatile SpeedData speedData;//通过extern引用同一个变量
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim1;
extern UART_HandleTypeDef huart1;

static volatile float speed_l,speed_r;
//在stm32fxx_it.c文件中得到相邻两个脉冲的时间间隔
volatile uint32_t speed_period_l;
volatile uint32_t speed_period_r;
//记录时间用于下一次计算
volatile uint32_t speed_last_l;
volatile uint32_t speed_last_r;
//记录系统时间用于判断是否超时
volatile uint32_t speed_tick_l;
volatile uint32_t speed_tick_r;

void Speed_Init(void)
{
	__HAL_TIM_SET_COUNTER(&htim3, 0);
	__HAL_TIM_SET_COUNTER(&htim4, 0);
	HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
	HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
	
	HAL_TIM_Base_Start_IT(&htim1);//启动10ms时基
	//打开内核计数器DWT
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->CYCCNT = 0;
	DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
	//EXTI6
	GPIO_InitTypeDef gi = {0};
	gi.Pin = GPIO_PIN_6;
	gi.Mode = GPIO_MODE_IT_RISING;
	gi.Pull = GPIO_NOPULL;
	HAL_GPIO_Init(GPIOA, &gi);
	//EXTI7
	gi.Pin = GPIO_PIN_7;
	HAL_GPIO_Init(GPIOB, &gi);
	
	HAL_NVIC_SetPriority(EXTI9_5_IRQn, 2,0);
	HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	if(htim == &htim1)
	{
		//判断是否为有效脉冲以及是否超时
		if(speed_period_l && (HAL_GetTick() - speed_tick_l <= 100))
			speedData.rmp_l = 60.0f * 72000000.0f / (364.0f * (float)speed_period_l);
		else
			speedData.rmp_l = 0.0f;//超时说明此时小车静止
		if(speed_period_r && (HAL_GetTick() - speed_tick_r <= 100))
			speedData.rmp_r = 60.0f * 72000000.0f / (364.0f * (float)speed_period_r);
		else
			speedData.rmp_r = 0.0f;//超时说明此时小车静止
		if((TIM3->CR1 & TIM_CR1_DIR) != 0)
		{
			speedData.rmp_l = -speedData.rmp_l;
			speedData.dir_l = -1;
		}
		else speedData.dir_l = 1;
		if((TIM4->CR1 & TIM_CR1_DIR) != 0) 
		{
			speedData.rmp_r = -speedData.rmp_r;
			speedData.dir_r = -1;
		}
		else speedData.dir_r = 1;
		//读取CNT的数值
		uint16_t cnt_l = __HAL_TIM_GET_COUNTER(&htim3);
		uint16_t cnt_r = __HAL_TIM_GET_COUNTER(&htim4);//获取10ms内的计数
		__HAL_TIM_SET_COUNTER(&htim3, 0);
		__HAL_TIM_SET_COUNTER(&htim4, 0);//清零等待下一次计数
		//交叉验证(检验测周法是否失准)
		float m_rmp_l = (float)cnt_l * 4.1209f;
		float m_rmp_r = (float)cnt_r * 4.1209f;
		static int16_t bad_cnt_l = 0;
		static int16_t bad_cnt_r = 0;
		if(fabs(m_rmp_l - fabs(speedData.rmp_l)) > 5.0f * fabs(speedData.rmp_l)) bad_cnt_l++;
		else bad_cnt_l = 0;
		if(fabs(m_rmp_r - fabs(speedData.rmp_r)) > 5.0f * fabs(speedData.rmp_r)) bad_cnt_r++;
		else bad_cnt_r = 0;
		if(bad_cnt_l >= 3) speedData.rmp_l = m_rmp_l * speedData.dir_l;
		if(bad_cnt_r >= 3) speedData.rmp_r = m_rmp_r * speedData.dir_r;

		PID_Speed(&pid_left, &pid_right, 25.0f, 25.0f);
		
		speed_l = speedData.rmp_l;
		speed_r = speedData.rmp_r;
		
		//记录此时的时间
		speedData.tick_ms = HAL_GetTick();
	}
	else return;
}

void Speed_Printf(void)
{
	UART_Printf("%.2f,%.2f,%.2f,%.2f\r\n", speed_l, speed_r,pid_left.out,pid_right.out);
}

//判断函数，如果在得到数据后时间超过20ms说明时效性弱。
bool Speed_Judge(SpeedData *out)
{
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	*out = speedData;
	__set_PRIMASK(primask);
	
	return (HAL_GetTick() - out->tick_ms) <= SPEED_MAX_MS;
}


