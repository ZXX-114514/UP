#ifndef __CAN_H
#define __CAN_H

#include "main.h"
#include "dm4310.h"
#include "gm6020.h"
#define REMOTE_CAN_ID   0x301
#define PITCH_RC_SCALE  0.0001f
#define YAW_RC_SCALE    0.00005f
void CAN_Filter_Init(void);
void CAN_Start(void);
void CAN_Send_Data(uint16_t id,uint8_t *data);
void CAN2_Send_Data(uint16_t id, uint8_t *data);
typedef struct
{
    int16_t pitch_cmd;
    int16_t yaw_cmd;
    uint8_t s1;
    uint8_t s2;
    uint32_t update_cnt;
} RemoteCanCmd_t;
extern volatile uint32_t dm4310_rx_tick;
extern volatile uint32_t dm4310_rx_cnt;
extern volatile uint8_t dm4310_online;
extern volatile RemoteCanCmd_t remote_can_cmd;
#endif
