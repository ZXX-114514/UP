#include "pid.h"
#include "dm4310.h"
#include "gm6020.h"
#include "ucan.h"
void PID_Init(PID_t *pid,float kp,float ki,float kd,float i_max,float out_max)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
	  pid->i_max = i_max;
	  pid->out_max = out_max;
    pid->error = 0;
    pid->last_error = 0;
    pid->i_out = 0;
    pid->output = 0;
}
float p_PID_Calc(PID_t *pid,float target,float measure)
{
    // 当前误差
    pid->error = target - measure;
    // P=kp*err
		// 最短路径限制
    while(pid->error > 3.1415926535f)
    {
        pid->error -= 2 * 3.1415926535f;
    }

    while(pid->error < -3.1415926535f)
    {
        pid->error += 2 * 3.1415926535f;
    }

    pid->p_out = pid->kp * pid->error;
	  pid->i_out += pid->ki *  pid->error;
	  if(pid->i_out > pid->i_max)
			pid->i_out = pid->i_max;
    if(pid->i_out < -pid->i_max)
      pid->i_out = -pid->i_max;
    pid->d_out = pid->kd * (pid->error - pid->last_error);
    // 输出
    pid->output = pid->p_out + pid->i_out +pid->d_out;
    // 保存上次误差
    pid->last_error = pid->error; 
		
		  if(pid->output > pid->out_max)
			pid->output = pid->out_max;
    if(pid->output < -pid->out_max)
      pid->output = -pid->out_max;
		
    return pid->output;
}
float v_PID_Calc(PID_t *pid,float target,float measure)
{
    float p_out;
    float d_out;
    // 当前误差
    pid->error = target - measure;
    // P=kp*err
    p_out = pid->kp * pid->error;
	  pid->i_out += pid->ki *  pid->error;
	  if(pid->i_out > pid->i_max)
			pid->i_out = pid->i_max;
    if(pid->i_out < -pid->i_max)
      pid->i_out = -pid->i_max;
    d_out = pid->kd * (pid->error - pid->last_error);
    // 输出
    pid->output = p_out + pid->i_out + d_out;
    // 保存上次误差
    pid->last_error = pid->error; 
		
		  if(pid->output > pid->out_max)
			pid->output = pid->out_max;
    if(pid->output < -pid->out_max)
      pid->output = -pid->out_max;
		
    return pid->output;
}
void PID_Protect_Angle(PID_t *pid)
{
	if(pid->ref - pid->fdb > 4096)
	{
		pid->fdb+=8190;
	}
	else if(pid->ref - pid->fdb < -4096)
	{
		pid->fdb-=8190;
	}
}

 void PID_Protect_Ink(PID_t *pid)
{
	if(pid->ref - pid->fdb > 180)
	{
		pid->fdb+=360;
	}
	else if(pid->ref - pid->fdb < -180)
	{
		pid->fdb-=360;
	}
}

float PID_Calc_Angle(PID_t *PID, float ref, float fdb)//PID运算函数（目标，实际）
{
  PID->ref = ref;
  PID->fdb = fdb;

	PID_Protect_Angle(PID);//过零保护

  PID->err[1] = PID->err[0];
  PID->err[0] = PID->ref - PID->fdb;
  
  PID->p_out  = PID->kp * PID->err[0];
  PID->i_out += PID->ki * PID->err[0];
  PID->d_out  = PID->kd * (PID->err[0] - PID->err[1]);
  PID->i_out=Limit_Min_Max(PID->i_out, -PID->i_max, PID->i_max);
  
  PID->output = PID->p_out + PID->i_out + PID->d_out;
  PID->output=Limit_Min_Max(PID->output, -PID->out_max, PID->out_max);
  return PID->output;
}

float PID_Calc_Ink(PID_t *PID, float ref, float fdb)//PID运算函数（目标，实际）
{
  PID->ref = ref;
  PID->fdb = fdb;

	PID_Protect_Ink(PID);//过零保护

  PID->err[1] = PID->err[0];
  PID->err[0] = PID->ref - PID->fdb;
  
  PID->p_out  = PID->kp * PID->err[0];
  PID->i_out += PID->ki * PID->err[0];
  PID->d_out  = PID->kd * (PID->err[0] - PID->err[1]);
  PID->i_out=Limit_Min_Max(PID->i_out, -PID->i_max, PID->i_max);
  
  PID->output = PID->p_out + PID->i_out + PID->d_out;
  PID->output=Limit_Min_Max(PID->output, -PID->out_max, PID->out_max);
  return PID->output;
}

float PID_Calc_Speed(PID_t *PID, float ref, float fdb)//PID运算函数（目标，实际）
{
  PID->ref = ref;
  PID->fdb = fdb;

  PID->err[1] = PID->err[0];
  PID->err[0] = PID->ref - PID->fdb;

  PID->p_out  = PID->kp * PID->err[0];
  PID->i_out += PID->ki * PID->err[0];
  PID->d_out  = PID->kd * (PID->err[0] - PID->err[1]);
  PID->i_out=Limit_Min_Max(PID->i_out, -PID->i_max, PID->i_max);
  
  PID->output = PID->p_out + PID->i_out + PID->d_out;
  PID->output=Limit_Min_Max(PID->output, -PID->out_max, PID->out_max);
  return PID->output;
}

/**
 * @brief 限制一个整数变量 value 在指定的最小值 min 和最大值 max 之间
 * @param value 输入值
 * @param min 最小值
 * @param max 最大值
 * @return 
 */
int Limit_Min_Max(int value,int min,int max)
{
	if(value<min)
		return min;
	else if(value>max)
		return max;
	else return value;
}
