#include "Action.h"

/*
*动作功能实现文件
*PID_Speed负责统一速度调控(最低速度25rmp/min)
*MPU6050_Yaw负责输出偏航角
*/

/*盲走函数*/
void walk_blindly(float target_rmp, float target_yaw)
{
	float err = target_yaw - MPU6050_Yaw();
	while(err > 180.0f)  err -= 360.0f;
	while(err < -180.0f) err += 360.0f;
	if(fabs(err) < 2.0f) 
		PID_Speed(&pid_left, &pid_right, target_rmp, target_rmp);
	if(fabs(err) > 60.0f)
	{
		if(err > 0)
		{
			PID_Speed(&pid_left, &pid_left, 25.0f, -25.0f);
		}
		else
		{
			PID_Speed(&pid_left, &pid_right, -25.0f, 25.0f);
		}
	}
	
	
}
