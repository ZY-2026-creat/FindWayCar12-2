#ifndef __FINDLINE_H
#define __FINDLINE_H

#include "No_Mcu_Ganv_Grayscale_Sensor_Config.h"
#include "PID.h"

int32_t Count_Weight(No_MCU_Sensor *sensor);
unsigned char Car_FindLine(volatile PID_t *pid_l, volatile PID_t *pid_r, No_MCU_Sensor *sensor);
unsigned char Check_Offline(No_MCU_Sensor *sensor);

#endif
