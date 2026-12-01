#include "PID.h"

#define rmp_pwm    13.0f     //rmp到PWM的数值转换，用于前馈
#define out_limit  1500.0f //PID修正量上限
#define PWM_LIMIT  2400.0f //最终PWM的限幅
#define dt 0.01f

//结构体初始化
volatile PID_t pid_left = {
	.kp = 3.0f,
	.ki = 10.0f,
	.kd = 0.0f,
	.err1 = 0.0f,
	.err2 = 0.0f,
	.out = 0.0f,
	.target = 0.0f
};

volatile PID_t pid_right = {
	.kp = 3.0f,
	.ki = 10.0f,
	.kd = 0.0f,
	.err1 = 0.0f,
	.err2 = 0.0f,
	.out = 0.0f,
	.target = 0.0f
};


//解算调整量
float PID_Update(volatile PID_t *pid_t,float actual_rmp, float target_rmp)
{
	if(fabs(actual_rmp) < 2.0f)
	{
		pid_t->out = 0.0f;
    pid_t->err1 = 0.0f;
    pid_t->err2 = 0.0f;
    return 0.0f;
	}
	
	//解算当前误差需要输出的调整量
	float err = target_rmp - actual_rmp;
	float dout = pid_t->kp * (err - pid_t->err1) 
		+ pid_t->ki * err*dt 
		+ pid_t->kd * (err - 2.0f*pid_t->err1 + pid_t->err2) / dt;
	//储存上一次误差，和上上次误差用于下一次解算
	pid_t -> err2 = pid_t -> err1;
	pid_t -> err1 = err;
	if(fabs(err) < 0.5f) { return pid_t->out; }
	
	//抗饱和
	if(!((pid_t->out >= out_limit && dout > 0.0f) || (pid_t->out <= -out_limit && dout < 0.0f)))
	{
		pid_t->out += dout;
	}
	
	if(pid_t->out >  out_limit) pid_t->out =  out_limit;
	if(pid_t->out < -out_limit) pid_t->out = -out_limit;
	
	return pid_t->out;
}

//前馈 + 速度调节
void PID_Speed(volatile PID_t *p_l, volatile PID_t *p_r ,float target_l, float target_r)
{
	p_l->target = target_l;
	p_r->target = target_r;
	float u_l = rmp_pwm * target_l + PID_Update(&pid_left, speedData.rmp_l, target_l);
	float u_r = rmp_pwm * target_r + PID_Update(&pid_right, speedData.rmp_r, target_r);
	
	if(u_l >  PWM_LIMIT) u_l =  PWM_LIMIT;
	if(u_l < -PWM_LIMIT) u_l = -PWM_LIMIT;
	if(u_r >  PWM_LIMIT) u_r =  PWM_LIMIT;
	if(u_r < -PWM_LIMIT) u_r = -PWM_LIMIT;
	
	Motor_Output_L((int16_t)u_l);
	Motor_Output_R((int16_t)u_r);
}





