#ifndef __DM4310_H
#define __DM4310_H
#define P_MAX  3.14159
#define P_MIN -3.14159
#define V_MAX  30
#define V_MIN -30
#define T_MAX  7
#define T_MIN -7
#define KP_MAX  500
#define KP_MIN    0
#define KD_MAX    5
#define KD_MIN    0
#include <stdint.h>

typedef struct
{
    uint8_t id;
    uint8_t err;

    uint16_t pos_raw;
    uint16_t vel_raw;
    uint16_t torque_raw;

    uint8_t mos_temp;
    uint8_t rotor_temp;
	float position;
    float velocity;
    float torque; 
}DM4310_Feedback_t;
typedef struct
{
    uint8_t id;
    uint16_t  p_des;   // rad
    uint16_t  v_des;   // rad/s
    uint16_t  kp;
    uint16_t  kd;
    uint16_t  t_ff;    // Nm
}MIT_Cmd_t;

extern MIT_Cmd_t motor_cmd;
extern DM4310_Feedback_t dm4310;
extern uint16_t dm4310_send_id;

// 解码函数声明
void DM4310_Decode(uint8_t *rx_data, DM4310_Feedback_t *motor);
void ctrl_dm4310(float _pos, float _vel,float _KP, float _KD, float _torq,uint8_t *tx_data);
void DM4310_Enable(uint16_t id);
void DM4310_Disable(uint16_t id);
void DM4310_SaveZero(uint16_t id);
float uint_to_float(int x_int, float x_min, float x_max, int bits);
int float_to_uint(float x, float x_min, float x_max, int bits);
#endif
