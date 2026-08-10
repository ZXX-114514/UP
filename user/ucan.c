#include "can.h"
#include "ucan.h" 
#include "dm4310.h"
#include "gm6020.h"
#include "cmsis_os.h"
extern volatile float target_pitch;
extern volatile float target_yaw;
volatile uint32_t can_id;
volatile uint32_t can2_id;
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
float pitch_delta=0;
float yaw_delta=0;
float s1=0;
int16_t pitch_cmd = 0;
int16_t yaw_cmd   = 0;
volatile RemoteCanCmd_t remote_can_cmd = {0};
volatile uint32_t dm4310_rx_cnt = 0;
volatile uint32_t dm4310_rx_tick = 0;
volatile uint8_t dm4310_online = 0;

volatile uint32_t can_rx_irq_cnt = 0;
volatile uint32_t can1_callback_cnt = 0;
volatile uint32_t can2_callback_cnt = 0;
volatile uint32_t can2_getmsg_ok = 0;
volatile uint32_t can2_getmsg_err = 0;
volatile uint32_t can2_stdid = 0;
void CAN_Start(void)
{
    HAL_CAN_Start(&hcan1);
		HAL_CAN_Start(&hcan2);
    HAL_CAN_ActivateNotification(&hcan1,CAN_IT_RX_FIFO0_MSG_PENDING);
		HAL_CAN_ActivateNotification(&hcan2,CAN_IT_RX_FIFO0_MSG_PENDING);
}
void CAN_Filter_Init(void)
{
    CAN_FilterTypeDef filter;
    filter.FilterActivation = ENABLE;
    filter.FilterBank = 0;
    filter.FilterFIFOAssignment =CAN_FILTER_FIFO0;
    filter.FilterIdHigh = 0;
    filter.FilterIdLow = 0;
    filter.FilterMaskIdHigh = 0;
    filter.FilterMaskIdLow = 0;
    filter.FilterMode =CAN_FILTERMODE_IDMASK;
    filter.FilterScale =CAN_FILTERSCALE_32BIT;
		// CAN1
    filter.FilterBank = 0;
    filter.SlaveStartFilterBank = 14;
    HAL_CAN_ConfigFilter(&hcan1, &filter);
    // CAN2
    filter.FilterBank = 14;
    HAL_CAN_ConfigFilter(&hcan2, &filter);
}
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];
    if (hcan->Instance == CAN1)
    {   
				can1_callback_cnt++;//测试
        HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);
		    can_id = rx_header.StdId;
        if(rx_header.StdId == 0x16)
        {
            DM4310_Decode(rx_data, &dm4310);
					  dm4310_rx_cnt++;
					  dm4310_rx_tick = HAL_GetTick();
            dm4310_online = 1;
        }
    }
	  if(hcan->Instance == CAN2)
		{
			  HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);
		    can2_id = rx_header.StdId;
        if(rx_header.StdId == 0x205)
        {
            GM6020_Decode(rx_data, &gm6020);
        }
        if (rx_header.StdId == REMOTE_CAN_ID)
        {
						remote_can_cmd.pitch_cmd = (int16_t)(rx_data[0] | (rx_data[1] << 8));
						remote_can_cmd.yaw_cmd   = (int16_t)(rx_data[2] | (rx_data[3] << 8));
						remote_can_cmd.s1        = rx_data[4];
						remote_can_cmd.s2        = rx_data[5];
					  remote_can_cmd.update_cnt++;
            can2_callback_cnt++;
        }
			}
}
void CAN_Send_Data(uint16_t id,uint8_t *data)
{
    CAN_TxHeaderTypeDef tx_header;
    uint32_t mailbox;
    tx_header.StdId = id; // 设置标准ID
    tx_header.RTR = CAN_RTR_DATA; // 数据帧
    tx_header.IDE = CAN_ID_STD; // 标准ID
    tx_header.DLC = 8; // 数据长度为8字节
    tx_header.TransmitGlobalTime = DISABLE; // 不发送全局时间戳

		mailbox = CAN_TX_MAILBOX0;
    HAL_CAN_AddTxMessage(&hcan1, &tx_header,data, &mailbox);
}
void CAN2_Send_Data(uint16_t id, uint8_t *data)
{
    CAN_TxHeaderTypeDef tx_header;
    uint32_t mailbox;

    tx_header.StdId = id;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.IDE = CAN_ID_STD;
    tx_header.DLC = 8;
    tx_header.TransmitGlobalTime = DISABLE;

    HAL_CAN_AddTxMessage(&hcan2, &tx_header, data, &mailbox);
}
