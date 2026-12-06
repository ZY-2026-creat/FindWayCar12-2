#ifndef __MOTOR_H
#define __MOTOR_H

#include "stdint.h"

void Motor_Output_L(int16_t pwm);
void Motor_Output_R(int16_t pwm);
void Motor_Standby(void);
void Motor_Start(int16_t pwm);
void Motor_Brake(void);
	
#endif
