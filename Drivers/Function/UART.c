#include "main.h"
#include "stm32f1xx_hal.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

extern UART_HandleTypeDef huart1;

void UART_Printf(const char *format, ...)
{
	char tmp[128];
	va_list argptr;
	va_start(argptr,format);
	vsprintf((char*)tmp, format, argptr);
	va_end(argptr);
	HAL_UART_Transmit(&huart1, (const uint8_t*)&tmp, strlen(tmp), 10);
}
