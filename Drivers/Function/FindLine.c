#include "stm32f1xx_hal.h"
#include "No_Mcu_Ganv_Grayscale_Sensor_Config.h"
#include "PID.h"
#include "Speed.h"
#include <stdlib.h>
#include <math.h>

#define rmp_min 25.0f
#define rmp_max 100.0f
#define rmp_straight 50.0f
#define Kd 0.003f

//设置速度差
volatile float diff;
//用于D项调节防过冲
volatile int32_t e_prev;

/*该文件为循迹的权重分配以及循迹动作的实现*/

/*
*循迹模块全黑时为0， 全白时为4096
*/

int8_t weight[8] = {-4, -3, -2, -1, 1, 2, 3, 4};

/*计算权重*/
int32_t Count_Weight(No_MCU_Sensor *sensor)
{
	int32_t err = 0;
	for(int8_t i = 0; i <= 7; i++)
	{
		err += sensor->Normal_value[i] * weight[i];
	}
	return err;
}

/*防止调节过快*/
float Prevent_Out(int32_t err)
{
    float diff_d = Kd * (float)(err - e_prev);   // 有符号差，不是绝对值差
    if (diff_d >  5.0f) diff_d =  5.0f;
    if (diff_d < -5.0f) diff_d = -5.0f;
    e_prev = err;
    return diff_d;
}

/*
*权重关联速度
*经过测量得到当黑线在小车左侧(向左转)时err = 18000-20000
*当黑线在小车右侧(向右转)时err = -17000 到 -18000
*在-2000到2000范围内黑线基本在中间
*/
unsigned char Car_FindLine(volatile PID_t *pid_l, volatile PID_t *pid_r, No_MCU_Sensor *sensor)
{
	float target_l, target_r;
	int32_t err = Count_Weight(sensor);
	float diff_d = Prevent_Out(err);
	//黑线基本在中间的情况
	if(abs(err) <= 1500)
	{
		PID_Speed(pid_l, pid_r, 50.0f, 50.0f);
		return 1;
	}
	//黑线接近小车中间的情况
	else if(abs(err) > 1500 && abs(err) < 6000)
	{
		//需要左转
		if(err > 0)
		{
			diff = (abs(err)- 1500)/500.0f;
			
			target_r = 50.0f + diff + diff_d;
			target_l = 50.0f - diff - diff_d;
			PID_Speed(pid_l, pid_r, target_l, target_r);
			return 1;
		}
		//需要右转
		if(err < 0)
		{
			diff = (abs(err)- 1500)/500.0f;
			target_l = 50.0f + diff - diff_d;
			target_r = 50.0f - diff + diff_d;
			PID_Speed(pid_l, pid_r, target_l, target_r);
			return 1;
		}
	}
	else
	{
		//需要左转
		if(err > 0)
		{
			diff = (abs(err)- 6000)/250.0f;
			target_r = 50.0f + diff + diff_d;
			target_l = 50.0f - diff - diff_d;
			if(target_l > rmp_max) target_l = rmp_max;
			if(target_l < rmp_min) target_l = rmp_min;
			if(target_r > rmp_max) target_r = rmp_max;
			if(target_r < rmp_min) target_r = rmp_min;
			PID_Speed(pid_l, pid_r, target_l, target_r);
			return 1;
		}
		//需要右转
		if(err < 0)
		{
			diff = (abs(err)- 1500)/500.0f;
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
	return 0;
}



