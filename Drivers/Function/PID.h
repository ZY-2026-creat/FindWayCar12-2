#ifndef __PID_H
#define __PID_H

#include "main.h"
#include "Speed.h"
#include "Motor.h"
#include <Math.h>

typedef struct{
	float kp, ki, kd;
	float err1, err2;
	float out;
	float target;
}PID_t;

volatile extern PID_t pid_left;
volatile extern PID_t pid_right;

float PID_Update(volatile PID_t *pid_t,float actual_rmp, float target_rmp);
void PID_Speed(volatile PID_t *p_l, volatile PID_t *p_r ,float target_l, float target_r);

#endif
