#include "stm32f1xx_hal.h"
#include "No_Mcu_Ganv_Grayscale_Sensor_Config.h"
#include "PID.h"
#include "Speed.h"
#include <stdlib.h>
#include <math.h>

#define rmp_min 25.0f
#define rmp_max 100.0f
#define rmp_straight 50.0f
#define Kd 0.005f


static float diff;//设置速度差

volatile int32_t e_prev;//用于D项调节防过冲

static uint8_t offline_cnt;//用于判断脱线的次数

static float last_rmp_l;//记录上一次的速度(用于脱线后，保持差速循迹)
static float last_rmp_r;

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

/*判断脱线的函数*/
//1表示正常循迹，0表示脱线
unsigned char Check_Offline(No_MCU_Sensor *sensor)
{
	uint8_t n = 0;
	for(uint8_t i = 0; i < 8; i++)
	{
		if(sensor->Normal_value[i] < 2500) n++;
	}
	if(n > 0) return 1;
	else return 0;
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
	int32_t err = Count_Weight(sensor) - 1000;//减去居中时的偏置
	float diff_d = Prevent_Out(err);
	
	if(Check_Offline(sensor) == 0)
	{
		if(offline_cnt < 50) offline_cnt++;
		//脱线：下一步操作(这里以停止来演示)
		
		//+-5适用于右转弯
		PID_Speed(pid_l, pid_r, last_rmp_l + 5.0f, last_rmp_r - 5.0f);
		return 1;
	}
	offline_cnt = 0;//重新找到线时，将丢失累加清零
	
	//黑线基本在中间的情况
	if(abs(err) <= 300)
	{
		PID_Speed(pid_l, pid_r, 50.0f, 50.0f);
		last_rmp_l = 50.0f;
		last_rmp_r = 50.0f;
		return 1;
	}
	//黑线接近小车中间的情况
	else if(abs(err) > 300 && abs(err) < 6000)
	{
		//需要左转
		if(err > 0)
		{
			diff = (abs(err)- 300)/500.0f;
			
			target_r = 50.0f + diff + diff_d;
			target_l = 50.0f - diff - diff_d;
			PID_Speed(pid_l, pid_r, target_l, target_r);
			last_rmp_l = target_l;
			last_rmp_r = target_r;
			return 1;
		}
		//需要右转
		if(err < 0)
		{
			diff = (abs(err)- 300)/500.0f;
			target_l = 50.0f + diff - diff_d;
			target_r = 50.0f - diff + diff_d;
			PID_Speed(pid_l, pid_r, target_l, target_r);
			last_rmp_l = target_l;
			last_rmp_r = target_r;
			return 1;
		}
	}
	else
	{
		//需要左转
		if(err > 0)
		{
			//11.4f防止速度在6000时没有修正和初始修正量过小不合理
			diff = (abs(err)- 6000)/250.0f + 11.4f;
			target_r = 50.0f + diff + diff_d;
			target_l = 50.0f - diff - diff_d;
			if(target_l > rmp_max) target_l = rmp_max;
			if(target_l < rmp_min) target_l = rmp_min;
			if(target_r > rmp_max) target_r = rmp_max;
			if(target_r < rmp_min) target_r = rmp_min;
			PID_Speed(pid_l, pid_r, target_l, target_r);
			last_rmp_l = target_l;
			last_rmp_r = target_r;
			return 1;
		}
		//需要右转
		if(err < 0)
		{
			diff = (abs(err)- 6000)/250.0f + 9.0f;
			target_l = 50.0f + diff - diff_d;
			target_r = 50.0f - diff + diff_d;
			if(target_l > rmp_max) target_l = rmp_max;
			if(target_l < rmp_min) target_l = rmp_min;
			if(target_r > rmp_max) target_r = rmp_max;
			if(target_r < rmp_min) target_r = rmp_min;
			PID_Speed(pid_l, pid_r, target_l, target_r);
			last_rmp_l = target_l;
			last_rmp_r = target_r;
			return 1;
		}
	}
	return 1;
}



