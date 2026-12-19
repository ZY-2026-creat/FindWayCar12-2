#include "Action.h"

/*
*动作功能实现文件
*PID_Speed负责统一速度调控(最低速度25rmp/min)
*MPU6050_Yaw负责输出偏航角
*/

/*
*角度参考:
*第一个直道左偏yaw>0 右偏yaw<0
*第二个直道角度以180°为分界，左偏-180 右偏180
*/

#define target_rmp 50.0f
#define rmp_min 25.0f
#define rmp_max 100.0f
#define Kd 0.05f

//设置差速
static float diff;
static float e_prev;

/*防止调节过度*/
float Prevent_Over(float err)
{
	if(fabs(err - e_prev) >= 90.0f) return 0.0f;
	float diff_d = Kd * (err - e_prev);
	if (diff_d >  5.0f) diff_d =  5.0f;
  if (diff_d < -5.0f) diff_d = -5.0f;
	e_prev = err;
	return diff_d;
}

/*盲走函数*/
/*由于两个直道的偏航角度需要分别计算所以分为1，2*/
unsigned char walk_blindly_first(volatile PID_t *pid_l,volatile PID_t *pid_r,float target_yaw)
{
	float target_l, target_r;
	float err = target_yaw - MPU6050_Yaw();
	if(err > 180.0f) err -= 360.0f;
	if(err < -180.0f) err += 360.0f;
	float diff_d = Prevent_Over(err);
	if(fabs(err) < 2.0f) 
	{
		PID_Speed(&pid_left, &pid_right, target_rmp, target_rmp);
		return 1;
	}
	if(fabs(err) >= 2.0f && fabs(err) < 30.0f)
	{
		//右偏
		if(err > 0)
		{
			diff = (fabs(err) - 2.0f)*0.5f;
			target_l = 50.0f - diff - diff_d;
			target_r = 50.0f + diff + diff_d;
			PID_Speed(pid_l, pid_r, target_l, target_r);
			return 1;
		}
		//左偏
		else
		{
			diff = (fabs(err) - 2.0f)*0.5f;
			target_l = 50.0f + diff - diff_d;
			target_r = 50.0f - diff + diff_d;
			PID_Speed(pid_l, pid_r, target_l, target_r);
			return 1;
		}
	}
	else if(fabs(err) >= 30.0f && fabs(err) < 60.0f)
	{
		//右偏
		if(err > 0)
		{
			diff = (fabs(err) - 30.0f)*0.7f + 14.0f;
			target_l = 50.0f - diff - diff_d;
			target_r = 50.0f + diff + diff_d;
			if(target_l < rmp_min) target_l = rmp_min;
			if(target_r < rmp_min) target_r = rmp_min;
			PID_Speed(pid_l, pid_r, target_l, target_r);
			return 1;
		}
		//左偏
		else
		{
			diff = (fabs(err) - 30.0f)*0.7f + 14.0f;
			target_l = 50.0f + diff - diff_d;
			target_r = 50.0f - diff + diff_d;
			if(target_l < rmp_min) target_l = rmp_min;
			if(target_r < rmp_min) target_r = rmp_min;
			PID_Speed(pid_l, pid_r, target_l, target_r);
			return 1;
		}	
	}
	else if(fabs(err) >= 60.0f)
	{
		//右偏
		if(err > 0)
		{
			diff = (fabs(err) - 60.0f)*0.9f + 35.0f;
			target_l = 50.0f - diff - diff_d;
			target_r = 50.0f + diff + diff_d;
			if(target_l > rmp_max) target_l = rmp_max;
			if(target_l < rmp_min) target_l = rmp_min;
			if(target_r > rmp_max) target_r = rmp_max;
			if(target_r < rmp_min) target_r = rmp_min;
			PID_Speed(pid_l, pid_r, target_l, target_r);
			return 1;
		}
		else
		{
			diff = (fabs(err) - 60.0f)*0.9f + 35.0f;
			target_l = 50.0f + diff - diff_d;
			target_r = 50.0f - diff + diff_d;
			if(target_l > rmp_max) target_l = rmp_max;
			if(target_l < rmp_min) target_l = rmp_min;
			if(target_r > rmp_max) target_r = rmp_max;
			if(target_r < rmp_min) target_r = rmp_min;
			PID_Speed(pid_l, pid_r, target_l, target_r);
			return 1;
		}
	}
	return 1;
}

unsigned char walk_blindly_second(volatile PID_t *pid_l,volatile PID_t *pid_r)
{
	float target_l, target_r, target_yaw;
	target_yaw = (MPU6050_Yaw() < 0.0f) ? -180.0f : 180.0f;
	float err = target_yaw - MPU6050_Yaw();
	float diff_d = Prevent_Over(err);
	if(fabs(err) < 2.0f)
	{
		PID_Speed(&pid_left, &pid_right, target_rmp, target_rmp);
		return 1;
	}
	if(fabs(err) >= 2.0f && fabs(err) < 30.0f)
	{
		//右偏
		if(err > 0)
		{
			diff = (fabs(err) - 2.0f)*0.5f;
			target_l = 50.0f - diff - diff_d;
			target_r = 50.0f + diff + diff_d;
			PID_Speed(pid_l, pid_r, target_l, target_r);
			return 1;
		}
		//左偏
		else
		{
			diff = (fabs(err) - 2.0f)*0.5f;
			target_l = 50.0f + diff - diff_d;
			target_r = 50.0f - diff + diff_d;
			PID_Speed(pid_l, pid_r, target_l, target_r);
			return 1;
		}
	}
	else if(fabs(err) >= 30.0f && fabs(err) < 60.0f)
	{
		//右偏
		if(err > 0)
		{
			diff = (fabs(err) - 30.0f)*0.7f + 14.0f;
			target_l = 50.0f - diff - diff_d;
			target_r = 50.0f + diff + diff_d;
			if(target_l < rmp_min) target_l = rmp_min;
			if(target_r < rmp_min) target_r = rmp_min;
			PID_Speed(pid_l, pid_r, target_l, target_r);
			return 1;
		}
		//左偏
		else
		{
			diff = (fabs(err) - 30.0f)*0.7f + 14.0f;
			target_l = 50.0f + diff - diff_d;
			target_r = 50.0f - diff + diff_d;
			if(target_l < rmp_min) target_l = rmp_min;
			if(target_r < rmp_min) target_r = rmp_min;
			PID_Speed(pid_l, pid_r, target_l, target_r);
			return 1;
		}	
	}
	else if(fabs(err) >= 60.0f)
	{
		//右偏
		if(err > 0)
		{
			diff = (fabs(err) - 60.0f)*0.9f + 35.0f;
			target_l = 50.0f - diff - diff_d;
			target_r = 50.0f + diff + diff_d;
			if(target_l > rmp_max) target_l = rmp_max;
			if(target_l < rmp_min) target_l = rmp_min;
			if(target_r > rmp_max) target_r = rmp_max;
			if(target_r < rmp_min) target_r = rmp_min;
			PID_Speed(pid_l, pid_r, target_l, target_r);
			return 1;
		}
		else
		{
			diff = (fabs(err) - 60.0f)*0.9f + 35.0f;
			target_l = 50.0f + diff - diff_d;
			target_r = 50.0f - diff + diff_d;
			if(target_l > rmp_max) target_l = rmp_max;
			if(target_l < rmp_min) target_l = rmp_min;
			if(target_r > rmp_max) target_r = rmp_max;
			if(target_r < rmp_min) target_r = rmp_min;
			PID_Speed(pid_l, pid_r, target_l, target_r);
			return 1;
		}
	}
	return 1;
}

/*指定角度原地转弯*/
void Target_angle_turn(volatile PID_t *pid_l,volatile PID_t *pid_r,float target_angle)
{
	float diff_d;
	float target_l, target_r;
	float err = target_angle - MPU6050_Yaw();
	if(err > 180.0f) err -= 360.0f;
	if(err < -180.0f) err += 360.0f;
	if(fabs(err) <= 1.5f)
	{
		Motor_Brake();
	}
	if(fabs(err) > 1.5f)
	{
		//右偏
		if(err > 0)
		{
			diff_d = fabs(err) * 1.0f;
			target_l = -30.0f - diff_d;
			target_r = 30.0f + diff_d;
			if(target_l < -100.0f) target_l = -rmp_max;
			if(target_r > 100.0f) target_r = rmp_max;
			PID_Speed(pid_l, pid_r, target_l, target_r);
		}
		else
		{
			diff_d = fabs(err) * 1.0f;
			target_l = 30.0f + diff_d;
			target_r = -30.0f - diff_d;
			if(target_l > 100.0f) target_l = rmp_max;
			if(target_r > -100.0f) target_r = -rmp_max;
			PID_Speed(pid_l, pid_r, target_l, target_r);
		}
	}
}

/*黑线检测函数*/
unsigned char Check_line(No_MCU_Sensor *sensor)
{
	uint8_t n = 0;
	for(uint8_t i = 0; i < 8; i++)
	{
		if(sensor->Normal_value[i] < 2500) n++;
	}
	if(n > 0) return 1;//发现黑线(执行下一步)
	else return 0;//没有发现黑线
}

/*直道找线函数*/
unsigned char Lost_Find(volatile PID_t *pid_l,volatile PID_t *pid_r, No_MCU_Sensor *sensor)
{
	PID_Speed(pid_l, pid_r, 35.0f, -35.0f);
	static uint32_t last_tick = 0;//防止主循环2ms一圈与PID10ms为间隔时间冲突
	
	if(HAL_GetTick() - last_tick < 10) return 0;   // 10ms 才动一次 PID
	last_tick = HAL_GetTick();
	
	if(Check_line(sensor) == 1)
	{
			return 1;
	}
	else 
	{
		return 0;
	}
	return 0;
}


/*信号函数*/
unsigned char Show_Sign(uint8_t trigger, uint16_t stay_time)
{
	static uint8_t  busy = 0;
	static uint32_t on_tick = 0;

	if(trigger && !busy)                       // 只在“空闲 + 有触发”时启动
	{
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);   // BEEP 响 
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);     // LED 亮
		on_tick = HAL_GetTick();
		busy = 1;
		return 0;
	}

	if(busy && (HAL_GetTick() - on_tick >= stay_time))
	{
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);     // BEEP 停
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);   // LED 灭
		busy = 0;
		return 1;
	}

	return 0;
}

unsigned char Show_Sign_Light(uint16_t stay_time)
{
	static uint8_t  busy = 0;
	static uint32_t on_tick = 0;

	if(!busy)                       // 只在“空闲 + 有触发”时启动
	{
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);     // LED 亮
		on_tick = HAL_GetTick();
		busy = 1;
		return 0;
	}

	if(busy && (HAL_GetTick() - on_tick >= stay_time))
	{
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);   // LED 灭
		busy = 0;
		return 1;
	}

	return 0;
}

/*信号-阻塞版本*/
void Show_Sign_Block(uint16_t stay_time)
{
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET); 
	HAL_Delay(stay_time);
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);     // BEEP 停
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
}

/*串口输入路线函数，以及闪灯提示*/
void Input_Line(uint8_t *buf, uint16_t len)
{
	UART_Printf("Choose three lines\r\n");
	uint8_t send_sign = 0;
	while(!send_sign)
	{
		if(HAL_UART_Receive(&huart1, buf, len, 100) == HAL_OK)
		{
			//先进行大小写转化
			for(uint8_t i = 0; i < 3; i++)
			{
				if(buf[i] == 'L' || buf[i] == 'X')
				{
					buf[i] += 32;
				}
			}
			uint8_t flag = 1;//作为循环的信号
			for(uint8_t i = 0; i < 5 && flag; i++)
			{
				if(i < 3 && (buf[i] != 'l' && buf[i] != 'x'))
				{
						flag = 0;
						break;
				}
				if(buf[3] != '\r' && buf[4] != '\n')
				{
					flag = 0;
				}
			}
			if(flag == 1)
			{
				send_sign = 1;
				UART_Printf("Input Succeeded\r\n");
			}
			if(flag == 0)
			{
				UART_Printf("Input Error\r\n");
			}
		}
		Show_Sign_Light(100);//串口等待输入时，闪灯提示
	}
}
