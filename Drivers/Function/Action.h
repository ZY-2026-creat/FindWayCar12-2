#ifndef __ACTION_H
#define __ACTION_H

#include "main.h"
#include "stm32f1xx_hal.h"
#include "Motor.h"
#include "PID.h"
#include "MPU6050.h"
#include <math.h>
#include "No_Mcu_Ganv_Grayscale_Sensor_Config.h"

unsigned char walk_blindly_first(volatile PID_t *pid_l,volatile PID_t *pid_r,float target_yaw);
unsigned char walk_blindly_second(volatile PID_t *pid_l,volatile PID_t *pid_r);
unsigned char Check_line(No_MCU_Sensor *sensor);
void Target_angle_turn(volatile PID_t *pid_l,volatile PID_t *pid_r,float target_angle);
unsigned char Show_Sign(uint8_t trigger, uint16_t stay_time);
unsigned char Lost_Find(volatile PID_t *pid_l,volatile PID_t *pid_r, No_MCU_Sensor *sensor);
void Show_Sign_Block(uint16_t stay_time);
unsigned char Show_Sign_Light(uint16_t stay_time);
void Input_Line(uint8_t *buf, uint16_t len);

#endif
