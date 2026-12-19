#include "Task.h"

//状态机
State_Car cur_state = S_Stay;
Problem_Line cur_line;

/*题目对应函数封装*/

/*静止初始化*/
unsigned char Total_Init(void)
{
	Speed_Init();
	Motor_Start(0);
	HAL_TIM_PeriodElapsedCallback(&htim1);
	UART_Printf("Motor_Init_Ok\r\n");
	MPU6050_Certain_Init();
	MPU6050_Calibrate();
	Seensor_StartInit();
	UART_Printf("Sensor_Init_OK\r\n");
	return 1;
}

/*封装需要循环调用的函数*/
void Sensor_while(void)
{
	MPU6050_Proc();
	No_Mcu_Ganv_Sensor_Task_Without_tick(&sensor);
}

/*第一题*/
unsigned char Problem_First(void)
{
	Total_Init();
	
	uint8_t Find_line_cnt = 0;
	while(1)
	{
		Sensor_while();
		walk_blindly_first(&pid_left, &pid_right, 0.0f);
		if(Check_line(&sensor) == 1)
		{
			if(Find_line_cnt < 50) 
			{
				Find_line_cnt++;
				continue;
			}
			else
			{
				Motor_Brake();
				break;
			}
		}
	}
	Find_line_cnt = 0;
	return 1;
}

/*第二题*/
unsigned char Problem_Second(void)
{
	Total_Init();
	cur_state = S_Straight_First;
	uint8_t Find_line_cnt = 0;//找线确认
	uint8_t Off_line_cnt = 0; //脱线确认
	uint8_t Action_Cnt = 0;   //记录动作次数
	uint8_t Sign_Send = 0;
	uint32_t Straight_lost_time = 0;//防止超时仍然未找到线
	uint8_t lost_sign = 0;
	while(1)
	{
		switch(cur_state)
		{
			//直走阶段
			case S_Straight_First:
				{
					if(!lost_sign)
					{
						Straight_lost_time = HAL_GetTick();
						lost_sign = 1;
					}
					else
					{
						//一旦时间超过6.5s，进入找线状态
						if(HAL_GetTick() - Straight_lost_time >= 6500)
						{
							cur_state = S_Off_Find;
							lost_sign = 0;
						}
					}
					Sensor_while();
					walk_blindly_first(&pid_left, &pid_right, 0.0f);
					if(Check_line(&sensor) == 1)
					{
						if(Find_line_cnt < 50) 
						{
							Find_line_cnt++;
							continue;
						}
						else
						{
							Find_line_cnt = 0;
							Off_line_cnt = 0;//进入循迹前将脱线计数清零
							lost_sign = 0;
							cur_state = S_FindLine;
							Sign_Send = 1;
							Action_Cnt++;
						}
					}
				}
				break;
			//第一次循迹&第二次循迹
			case S_FindLine:
			{
				Sensor_while();
				Car_FindLine(&pid_left, &pid_right, &sensor);
				if(Check_Offline(&sensor) == 0)
				{
					if(Off_line_cnt < 255) Off_line_cnt++;
					//脱线：下一步操作
					if(Off_line_cnt > 50)
					{
						if(Action_Cnt >= 3)
						{
							Motor_Brake();
							Sign_Send = 2;
							break;
						}
						cur_state = S_Straight_Second;
						Sign_Send = 1;
						Action_Cnt++;
					}
					else continue;
				}
				else Off_line_cnt = 0;
			}
			break;
			case S_Straight_Second:
			{
				Sensor_while();
				walk_blindly_second(&pid_left, &pid_right);
				if(!lost_sign)
					{
						Straight_lost_time = HAL_GetTick();
						lost_sign = 1;
					}
					else
					{
						//一旦时间超过6.5s，进入找线状态
						if(HAL_GetTick() - Straight_lost_time >= 6500)
						{
							cur_state = S_Off_Find;
							lost_sign = 0;
						}
					}
				if(Check_line(&sensor) == 1)
					{
						if(Find_line_cnt < 50) 
						{
							Find_line_cnt++;
							continue;
						}
						else
						{
							Find_line_cnt = 0;
							Off_line_cnt = 0;//进入循迹前将脱线计数清零
							cur_state = S_FindLine;
							Sign_Send = 1;
							Action_Cnt++;
						}
					}
			}
			break;
			case S_Off_Find:
			{
				Sensor_while();
				if(Lost_Find(&pid_left, &pid_right, &sensor) == 1)
				{
					//替代盲走结束
					Off_line_cnt = 0;//进入循迹前将脱线计数清零
					cur_state = S_FindLine;
					Sign_Send = 1;
					Action_Cnt++;
				}
				
			}
			break;
		}
		if(Sign_Send == 1)          // 普通事件
		{
			Show_Sign(1, 100);      // 触发一次
			Sign_Send = 0;          // 立刻消费，下帧 trigger=0
		}
		else if(Sign_Send == 2)     // 终点事件
		{
			if(Show_Sign(1, 100) == 1)
			{
				Sign_Send = 0;
				return 1;
			}
		}
		else
		{
			Show_Sign(0, 100);      // 没有事件，只让计时走完
		}
	}	
}

#define Target_yaw_1 -32.0f
#define Target_yaw_2 -148.0f

/*第三题*/
/*由于第四题需要循环调用第三题所以需要单独加循环*/
unsigned char Problem_Third(void)
{
	cur_state = S_Turn_First;
	uint8_t Find_line_cnt = 0;//找线确认
	uint8_t Off_line_cnt = 0; //脱线确认
	uint8_t Action_Cnt = 0;   //记录动作次数
	uint8_t Sign_Send = 0;
	uint32_t Straight_lost_time = 0;//防止超时仍然未找到线
	uint8_t lost_sign = 0;
	while(1)
	{
		switch(cur_state)
			{
				case S_Turn_First:
					{
						Sensor_while();
						Target_angle_turn(&pid_left, &pid_right, Target_yaw_1);
						if(fabs(Target_yaw_1 - MPU6050_Yaw()) <= 1.5f)
						{
							cur_state = S_Straight_First;
							Action_Cnt++;
						}
					}
					break;
				case S_Straight_First:
				{
					Sensor_while();
					walk_blindly_first(&pid_left, &pid_right, Target_yaw_1);
					if(!lost_sign)
					{
						Straight_lost_time = HAL_GetTick();
						lost_sign = 1;
					}
					else
					{
						//一旦时间超过6.5s，进入找线状态
						if(HAL_GetTick() - Straight_lost_time >= 6500)
						{
							cur_state = S_Off_Find;
							lost_sign = 0;
						}
					}
					if(Check_line(&sensor) == 1)
					{
							Find_line_cnt = 0;
							Off_line_cnt = 0;//进入循迹前将脱线计数清零
							lost_sign = 0;
							cur_state = S_FindLine;
							Sign_Send = 1;
							Action_Cnt++;

//						else
//						{
//							Find_line_cnt = 0;
//							Off_line_cnt = 0;//进入循迹前将脱线计数清零
//							lost_sign = 0;
//							cur_state = S_FindLine;
//							Sign_Send = 1;
//							Action_Cnt++;
//						}
					}
				}
				break;
				//第一次循迹&第二次循迹
				case S_FindLine:
				{
					Sensor_while();
					Car_FindLine(&pid_left, &pid_right, &sensor);
					if(Check_Offline(&sensor) == 0)
					{
						if(Off_line_cnt < 255) Off_line_cnt++;
						//脱线：下一步操作
						if(Off_line_cnt > 50)
						{
							if(Action_Cnt >= 5)
							{
								Motor_Brake();
								Sign_Send = 2;
								break;
							}
							cur_state = S_Turn_Second;
							Sign_Send = 1;
							Action_Cnt++;
						}
						else continue;
					}
					else Off_line_cnt = 0;
				}
				break;
				case S_Turn_Second:
				{
					Sensor_while();
					Target_angle_turn(&pid_left, &pid_right, Target_yaw_2);
					if(fabs(Target_yaw_2 - MPU6050_Yaw()) <= 1.5f)
					{
						cur_state = S_Straight_Second;
						Action_Cnt++;
					}
				}
				break;
				case S_Straight_Second:
				{
					Sensor_while();
					walk_blindly_first(&pid_left, &pid_right, Target_yaw_2);
					if(!lost_sign)
					{
						Straight_lost_time = HAL_GetTick();
						lost_sign = 1;
					}
					else
					{
						//一旦时间超过6.5s，进入找线状态
						if(HAL_GetTick() - Straight_lost_time >= 6500)
						{
							cur_state = S_Off_Find;
							lost_sign = 0;
						}
					}
					if(Check_line(&sensor) == 1)
					{
						Find_line_cnt = 0;
						Off_line_cnt = 0;//进入循迹前将脱线计数清零
						cur_state = S_FindLine;
						Sign_Send = 1;
						Action_Cnt++;
//						else
//						{
//							Find_line_cnt = 0;
//							Off_line_cnt = 0;//进入循迹前将脱线计数清零
//							cur_state = S_FindLine;
//							Sign_Send = 1;
//							Action_Cnt++;
//						}
					}
				}
				break;
				
			}
			if(Sign_Send == 1)          // 普通事件
			{
				Show_Sign(1, 100);      // 触发一次
				Sign_Send = 0;          // 立刻消费，下帧 trigger=0
			}
			else if(Sign_Send == 2)     // 终点事件
			{
				if(Show_Sign(1, 100) == 1)
				{
					Sign_Send = 0;
					return 1;
				}
			}
			else
			{
				Show_Sign(0, 100);      // 没有事件，只让计时走完
			}
	}
}

unsigned char Problem_Fourth(void)
{
	Total_Init();
	uint8_t i = 0;
	for(i = 0; i < 4; i++)
	{
		Problem_Third();
	}
	return 1;
}

unsigned char Problem_Fifth(void)
{
	uint8_t buf[5] = {0};
	Input_Line(buf, sizeof(buf));
	uint8_t line_num = 0;
	if(buf[line_num] == 'l') cur_line = Line_L;
	else if(buf[line_num] == 'x') cur_line = Line_X;
	else{
		UART_Printf("Line_Input_Error\r\n");
		return 0;
	}
	while(1)
	{
		if(line_num == 3)
		{
			Motor_Brake();
			return 1;
		}
		switch(cur_line)
		{
			case Line_L:
			{
				Problem_Second();
				line_num++;
				if(buf[line_num] == 'l') cur_line = Line_L;
				else if(buf[line_num] == 'x') cur_line = Line_X;
			}
			break;
			case Line_X:
			{
				Problem_Third();
				line_num++;
				if(buf[line_num] == 'l') cur_line = Line_L;
				else if(buf[line_num] == 'x') cur_line = Line_X;
			}
			break;
		}	
	}
}

unsigned char Problem_Sixth(void)
{
	
}

