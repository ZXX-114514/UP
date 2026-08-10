#ifndef __GM6020_H__
#define __GM6020_H__
#include "main.h"
extern CAN_HandleTypeDef hcan1;
#define MOTOR_FEEDBACK_ID   0x205
#define MOTOR_CONTROL_ID   0x1FF
typedef struct
{
  uint16_t angle;
  int16_t speed;
  int16_t current;
  uint8_t temp;
} GM6020_Feedback_t;
extern GM6020_Feedback_t gm6020;
extern GM6020_Feedback_t gm6020_16;
void MX_CAN1_Init(void);
void MotorData_Init(void);
void GM6020_Decode(uint8_t *rx_data, GM6020_Feedback_t *motor);
void ctrl_gm6020(int16_t *voltage,uint8_t *tx_data);
#endif /* __CAN_H__ */
