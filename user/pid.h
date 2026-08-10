#ifndef __PID_H
#define __PID_H

typedef struct
{
    float kp;
    float ki;
    float kd;
	
    float error;
    float last_error;
	
	  float ref;
    float fdb;
		float err[2];
	
    float i_max;
	  float out_max;
		
		float p_out;
	  float i_out; 
	  float d_out;
    float output;
}PID_t;
void PID_Init(PID_t *pid,float kp,float ki,float kd,float i_max,float out_max);
float p_PID_Calc(PID_t *pid,float target,float measure);
float v_PID_Calc(PID_t *pid,float target,float measure);
float PID_Calc_Angle(PID_t *PID, float ref, float fdb);
float PID_Calc_Speed(PID_t *PID, float ref, float fdb);
float PID_Calc_Ink(PID_t *PID, float ref, float fdb);
//float PID_Calc_Follow(PID_t *PID, float ref, float fdb);
int Limit_Min_Max(int value,int min,int max);
#endif
