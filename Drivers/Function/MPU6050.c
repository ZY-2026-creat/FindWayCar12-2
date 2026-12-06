#include "MPU6050.h"


MPU6050_Data MPU6050_data;

static float ax, ay, az;
static float gx, gy, gz;
static float gyro_bias[3] = {0.0f};
static float yaw_rate = 0.0f;

/* 写一个寄存器，返回 1 成功 */
static uint8_t MPU6050_WriteReg(uint8_t Reg, uint8_t Val)
{
    return (HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDRESS, Reg,
                              I2C_MEMADD_SIZE_8BIT, &Val, 1, 100) == HAL_OK) ? 1 : 0;
}

//MPU6050的初始化
uint8_t MPU6050_Init(void)
{
    uint8_t ok = 1;

    ok &= MPU6050_WriteReg(MPU6050_PWR_MGMT_1, 0x01);   // 唤醒，内部 8MHz 时钟
    HAL_Delay(50);                                      // 等内部时钟稳定再配置

    ok &= MPU6050_WriteReg(MPU6050_GYRO_CONFIG,  GYRO_FS_250);   // ±250°/s
    ok &= MPU6050_WriteReg(MPU6050_ACCEL_CONFIG, ACCEL_FS_2G);   // ±2g
    ok &= MPU6050_WriteReg(MPU6050_CONFIG,       DLPF_44HZ);     // DLPF

    MPU6050_DwtInit();
    return ok;                                          // 0 表示 I2C 没通
}

/*
*使用内核DWT计时(us)
*/
void MPU6050_DwtInit(void)
{
	if(!(CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk))
	{
		CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;//开启DWT
	}
	DWT->CYCCNT = 0; //清零计数器
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;// 使能周期计数
}

/*
*得到时间戳（计数器时间需要除以72得到us）
*dt = 当前时间戳 - 上一时间戳(用于姿态解算)
*/
uint32_t MPU6050_GetUs(void)
{
	return DWT->CYCCNT / 72;
}

/*
*MPU6050I2C读函数
*用于MPU6050的状态读取
*/
uint8_t MPU6050_Read_Reg(uint8_t Reg)
{
	uint8_t data = 0;
	HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDRESS, Reg, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);
	return data;
}

uint8_t MPU6050_ReadBrust(uint8_t StartReg, uint8_t* buf, uint8_t len)
{
	return HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDRESS, StartReg, I2C_MEMADD_SIZE_8BIT, buf, len, 100);
}

/*
*MPU6050数据处理函数
*返回1读取成功
*/
uint8_t MPU6050_GetData(void)
{
	uint8_t buf[14] = {0};
	if(MPU6050_ReadBrust(MPU6050_ACCEL_XOUT_H, buf, 14) == HAL_OK)
	{
		ax = (int16_t)(buf[0] << 8 | buf[1]) / 16384.0f;
		ay = (int16_t)(buf[2] << 8 | buf[3]) / 16384.0f;
		az = (int16_t)(buf[4] << 8 | buf[5]) / 16384.0f;
		MPU6050_data.temp  = (int16_t)(buf[6] << 8 | buf[7]) / 340.0f + 36.53f;
		gx = (int16_t)((buf[8]  << 8) | buf[9])  / 131.0f;
    gy = (int16_t)((buf[10] << 8) | buf[11]) / 131.0f;
    gz = (int16_t)((buf[12] << 8) | buf[13]) / 131.0f;	
	}
	else return 0;
	return 1;
}

/*
*静止标定函数
*上电后静止标定，采集500个数据消除静态误差
*/
uint8_t MPU6050_Calibrate(void)
{
	float sx = 0.0f, sy = 0.0f, sz = 0.0f;
	uint16_t ok_cnt = 0;
	for(int16_t i = 0; i < 500 ; i++)
	{
		if(MPU6050_GetData() == 0)
		{
			continue;   /* 读取失败则跳过该次，不累加垃圾值 */
		}
		sx += gx;
		sy += gy;
		sz += gz;
		ok_cnt++;
	}
	if(ok_cnt == 0)
	{
		return 0;   /* 一次都没读成功，说明 I2C 完全不通 */
	}
	gyro_bias[0] = sx / (float)ok_cnt;
	gyro_bias[1] = sy / (float)ok_cnt;
	gyro_bias[2] = sz / (float)ok_cnt;
	return 1;
}

/*
*解算函数
*/
void MPU6050_Proc(void)
{
	static uint32_t last_us = 0;
	static uint8_t static_cnt = 0;
	uint32_t now_us;
	float dt, wx, wy, wz, acc;
	float roll_acc, pitch_acc, sr, cr, cp;
	
	int8_t a = MPU6050_GetData();
	if(a == 0)
	{
		return;   /* 读取失败，直接返回，避免用无效数据解算出 NaN */
	}
	
	now_us = MPU6050_GetUs();//得到当前时间
	dt = (float)(uint32_t)(now_us - last_us) * 1.0e-6f;//转换为s
	last_us = now_us;
	if(dt <= 0.0f || dt > 0.2f) dt = 0.01f;
	
	//去初始偏差
	wx = gx - gyro_bias[0];
  wy = gy - gyro_bias[1];
  wz = gz - gyro_bias[2];
	
	//静止检测:角速度小而且合加速 = 1g(fabsf取绝对值返回float)
	acc = sqrtf(ax * ax + ay * ay + az * az);
	if(fabsf(wx) < 1.0f && fabsf(wy) < 1.0f && fabsf(wz) < 1.0f && fabsf(acc - 1.0f) < 0.15f)
	{
		if(static_cnt < 20) static_cnt++;//检测20次
	}
	else static_cnt = 0;
	
	//确认静止后，观测初始读数(作为零偏)
	if(static_cnt >= 20)
	{
		gyro_bias[0] += (gx - gyro_bias[0]) * 0.002f;//0.002f的作用是缓慢修正（前面已经有了具体的零偏值）
		gyro_bias[1] += (gy - gyro_bias[1]) * 0.002f;
    gyro_bias[2] += (gz - gyro_bias[2]) * 0.002f;
    wx = wy = wz = 0.0f;
	}
	
	//抑制静止时来回抖动累积成缓慢旋转
	if(fabsf(wx) < 0.3f) wx = 0.0f;
	if(fabsf(wy) < 0.3f) wy = 0.0f;
	if(fabsf(wz) < 0.3f) wz = 0.0f;
	
	//加速度计给出绝对倾角
	//atan2f(反三角)负责解算出弧度 / 180/pi 得到角度
	roll_acc = atan2f(ay, az) * 57.29578f;
	pitch_acc = atan2f(ax, sqrtf(ay * ay + az * az)) * 57.29578f;
	
	//互补滤波: 陀螺积分，慢速修正(偏移量+绝对倾角(0.98 / 0.02))
	MPU6050_data.Roll = 0.98f * (MPU6050_data.Roll + wx * dt) + 0.02f * roll_acc;
	MPU6050_data.Pitch = 0.98f * (MPU6050_data.Pitch + wy * dt) + 0.02f * pitch_acc;
	
	//yaw角度的计算
	sr = sinf(MPU6050_data.Roll / 57.29578f);
	cr = cosf(MPU6050_data.Roll / 57.29578f);
	cp = cosf(MPU6050_data.Pitch / 57.29578f);
	if(cp < 0.17f) cp = 0.17f; //±80° 之外不积分，此时cp -> 0（联系下面的计算）;
	yaw_rate = (wy * sr + wz * cr) / cp;  // wy * sin(roll) + wz * cos(roll) / cos(pitch) = wz
	if(static_cnt >= 20) yaw_rate = 0.0f; //静止时static_cnt会不断累加 >=20时说明标定完仍静止
	MPU6050_data.Yaw += yaw_rate * dt;  //由于dt的存在必定会有误差累积
	if(MPU6050_data.Yaw > 180.0f) MPU6050_data.Yaw -= 360.0f;//-180° ~ 180°
	if(MPU6050_data.Yaw < -180.0f) MPU6050_data.Yaw += 360.0f;
}


void MPU6050_Printf(void)
{
	UART_Printf("%.2f\r\n", MPU6050_Yaw());
}

float MPU6050_Yaw(void)
{
	return MPU6050_data.Yaw;
}


/*恢复I2C总线，避免重复上电后卡死*/
static void I2C1_BusRecovery(void)
{
    GPIO_InitTypeDef gpio = {0};
    uint8_t i;

    HAL_I2C_DeInit(&hi2c1);
    __HAL_RCC_GPIOB_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
    for (i = 0; i < 9; i++) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET); HAL_Delay(1);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);   HAL_Delay(1);
    }
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET); HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);   HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);   HAL_Delay(1);

    I2C1_ReInit();
}

/*
*确保初始化函数
*防止初始化失败，手动挂起I2C
*/

void MPU6050_Certain_Init(void)
{
	uint8_t bad_cnt = 0;
	while(MPU6050_Init() != 1)
	{
		bad_cnt++;
		if(bad_cnt >= 5)
		{
			bad_cnt = 0;
			 UART_Printf("MPU6050 init retry, bus recovery\r\n");
			I2C1_BusRecovery();
		}
		HAL_Delay(10);
	}
	UART_Printf("MPU6050 init ok\r\n");
}

