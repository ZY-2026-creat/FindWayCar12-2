#ifndef __TASK_H
#define __TASK_H

#include "main.h"
#include "stm32f1xx_hal.h"
#include "Motor.h"
#include "Speed.h"
#include "PID.h"
#include "MPU6050.h"
#include <math.h>
#include "No_Mcu_Ganv_Grayscale_Sensor_Config.h"
#include "Action.h"
#include "FindLine.h"
#include "String.h"

typedef enum{
	S_Stay,
	S_Straight_First,
	S_Straight_Second,
	S_FindLine,
	S_Turn_First,
	S_Turn_Second,
	S_Stop,
	S_Off_Find
}State_Car;

typedef enum{
	Line_L,
	Line_X
}Problem_Line;

unsigned char Total_Init(void);
unsigned char Problem_First(void);
unsigned char Problem_Second(void);
unsigned char Problem_Third(void);
unsigned char Problem_Fourth(void);
unsigned char Problem_Fifth(void);

#endif
