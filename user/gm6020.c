#include "gm6020.h"
#include "ucan.h"
GM6020_Feedback_t gm6020;   // 定义（全局变量）
GM6020_Feedback_t gm6020_16; //16进制数据
void MotorData_Init(void) {
    gm6020.angle = 0;
    gm6020.speed = 0;
    gm6020.current = 0;
    gm6020.temp = 0;
}
void GM6020_Decode(uint8_t *rx_data, GM6020_Feedback_t *motor)
{
  motor->angle = (rx_data[0] << 8) |(rx_data[1]);
	motor->speed = (rx_data[2] << 8) |(rx_data[3]);
	motor->current = (rx_data[4] << 8) |(rx_data[5]);
	motor->temp = rx_data[6];
	gm6020.angle = motor->angle ;
	gm6020.current = motor->current;
	gm6020.speed = motor->speed;
	gm6020.temp = motor->temp;
}
void ctrl_gm6020(int16_t *voltage,uint8_t *tx_data)
{
    tx_data[0] = (uint8_t)(voltage[0] >> 8);
    tx_data[1] = (uint8_t)(voltage[0]);
    tx_data[2] = 0;
    tx_data[3] = 0;
    tx_data[4] = 0;
    tx_data[5] = 0;
    tx_data[6] = 0;
    tx_data[7] = 0;
    CAN2_Send_Data (MOTOR_CONTROL_ID,tx_data);
}
