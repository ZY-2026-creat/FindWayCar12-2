#ifndef __MPU6050_H
#define __MPU6050_H

#include "main.h"
#include "stm32f1xx_hal.h"
#include "core_cm3.h"
#include <math.h>
#include "UART.h"

extern I2C_HandleTypeDef hi2c1;

//规定MPU6050寄存器对应功能的地址
#define  MPU6050_ADDRESS        0xD0
#define  MPU6050_SMPLRT_DIV     0x19
#define  MPU6050_CONFIG         0x1A
#define  MPU6050_GYRO_CONFIG    0x1B//陀螺仪量程配置
#define  MPU6050_ACCEL_CONFIG   0x1C//加速度计量程设置

#define  MPU6050_ACCEL_XOUT_H   0x3B
#define  MPU6050_ACCEL_XOUT_L   0x3C
#define  MPU6050_ACCEL_YOUT_H   0x3D
#define  MPU6050_ACCEL_YOUT_L   0x3E
#define  MPU6050_ACCEL_ZOUT_H   0x3F
#define  MPU6050_ACCEL_ZOUT_L   0x40
#define  MPU6050_TEMP_OUT_H     0x41
#define  MPU6050_TEMP_OUT_L     0x42
#define  MPU6050_GYRO_XOUT_H    0x43
#define  MPU6050_GYRO_XOUT_L    0x44
#define  MPU6050_GYRO_YOUT_H    0x45
#define  MPU6050_GYRO_YOUT_L    0x46
#define  MPU6050_GYRO_ZOUT_H    0x47
#define  MPU6050_GYRO_ZOUT_L    0x48

#define  MPU6050_PWR_MGMT_1     0x6B//电源管理
#define  MPU6050_PWR_MGMT_2     0x6C
#define  MPU6050_WHO_AM_I       0x75

//量程封装
/* 陀螺仪量程 */
#define GYRO_FS_250     0x00
#define GYRO_FS_500     0x08
#define GYRO_FS_1000    0x10
#define GYRO_FS_2000    0x18

/* 加速度计量程 */
#define ACCEL_FS_2G     0x00
#define ACCEL_FS_4G     0x08
#define ACCEL_FS_8G     0x10
#define ACCEL_FS_16G    0x18

/* 低通滤波 */
#define DLPF_260HZ      0
#define DLPF_184HZ      1
#define DLPF_94HZ       2
#define DLPF_44HZ       3
#define DLPF_21HZ       4
#define DLPF_10HZ       5
#define DLPF_5HZ        6

//结构体定义
typedef struct{
	float Yaw;
	float Pitch;
	float Roll;
	float temp;
}MPU6050_Data;

extern MPU6050_Data MPU6050_data;

//函数声明
void MPU6050_DwtInit(void);
uint8_t MPU6050_Init(void);
uint32_t MPU6050_GetUs(void);
uint8_t MPU6050_Read_Reg(uint8_t Reg);
uint8_t MPU6050_GetData(void);
uint8_t MPU6050_Calibrate(void);
void MPU6050_Proc(void);
void MPU6050_Printf(void);
float MPU6050_Yaw(void);
void MPU6050_Certain_Init(void);

#endif
