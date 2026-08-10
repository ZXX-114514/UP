#include "dm4310.h"
#include "ucan.h"
#include "main.h"
DM4310_Feedback_t dm4310={0};
MIT_Cmd_t motor_cmd={0};
// 解析4310位置速度模式反馈
void DM4310_Decode(uint8_t *rx_data, DM4310_Feedback_t *motor)
{
    motor->id  = rx_data[0] & 0x0F;
    motor->err = (rx_data[0] >> 4) & 0x0F;
    motor->pos_raw = (rx_data[1] << 8) | rx_data[2];// 解析16位位置
    motor->vel_raw = ((rx_data[3] << 4) | (rx_data[4] >> 4)) & 0x0FFF; // 解析12位速度
    motor->torque_raw = (((rx_data[4] & 0x0F) << 8) | rx_data[5]) & 0x0FFF; // 解析12位扭矩
    motor->mos_temp   = rx_data[6];// 温度
    motor->rotor_temp = rx_data[7];
	motor->position = uint_to_float(motor->pos_raw, P_MIN, P_MAX, 16); // (-12.5,12.5)
    motor->velocity = uint_to_float(motor->vel_raw, V_MIN, V_MAX, 12); // (-45.0,45.0)
    motor->torque = uint_to_float(motor->torque_raw, T_MIN, T_MAX, 12); // (-18.0,18.0)
}
void ctrl_dm4310(float _pos, float _vel,float _KP, float _KD, float _torq,uint8_t *tx_data)
{
   motor_cmd.id    = dm4310_send_id;
   motor_cmd.p_des = float_to_uint(_pos, P_MIN, P_MAX, 16);
   motor_cmd.v_des = float_to_uint(_vel, V_MIN, V_MAX, 12);
   motor_cmd.kp    = float_to_uint(_KP, KP_MIN, KP_MAX, 12);
   motor_cmd.kd    = float_to_uint(_KD, KD_MIN, KD_MAX, 12);
   motor_cmd.t_ff  = float_to_uint(_torq, T_MIN, T_MAX, 12);
   tx_data[0] = (motor_cmd.p_des >> 8);
   tx_data[1] = motor_cmd.p_des;
   tx_data[2] = (motor_cmd.v_des >> 4);
   tx_data[3] = ((motor_cmd.v_des&0xF)<<4)|(motor_cmd.kp >>8);
   tx_data[4] = motor_cmd.kp ;
   tx_data[5] = (motor_cmd.kd >> 4);
   tx_data[6] = ((motor_cmd.kd&0xF)<<4)|(motor_cmd.t_ff>>8);
   tx_data[7] = motor_cmd.t_ff;
   CAN_Send_Data (motor_cmd.id,tx_data);
}
float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
   float span = x_max - x_min;
	 float offset = x_min;
	 return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
}
int float_to_uint(float x, float x_min, float x_max, int bits)
{
   float span = x_max - x_min;
   float offset = x_min;
   return (int) ((x-offset)*((float)((1<<bits)-1))/span);
}
void DM4310_Enable(uint16_t id)
{
    uint8_t data[8] =
    {
        0xFF,0xFF,0xFF,0xFF,
        0xFF,0xFF,0xFF,0xFC
    };

    CAN_Send_Data(id,data);
}
void DM4310_Disable(uint16_t id)
{
    uint8_t data[8] =
    {
        0xFF,0xFF,0xFF,0xFF,
        0xFF,0xFF,0xFF,0xFD
    };

    CAN_Send_Data(id,data);
}
void DM4310_SaveZero(uint16_t id)
{
    uint8_t data[8] =
    {
        0xFF,0xFF,0xFF,0xFF,
        0xFF,0xFF,0xFF,0xFE
    };

    CAN_Send_Data(id,data);
}
