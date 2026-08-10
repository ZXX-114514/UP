/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "dm4310.h"
#include "pid.h"
#include "gm6020.h"
#include "remote.h"
#include "can.h"
#include "ucan.h"
#include "math.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define PI (3.1415926535f)
#define PITCH_MIN_RAD  2.5f   // 134.8°陀螺仪最小和最大角度
#define PITCH_MAX_RAD  3.4f   // 203.2°
#define PITCH_GEAR_RATIO  (-2.062f)   // 电机→云台角度/速度转换比
#define YAW_OFFSET_RAD  (-1.0821f)   // 单位弧度
#define RPM2RAD_S          (0.104719755f) // RPM -> rad/s
#define DEG2RAD            (0.01745329252f) // 度 -> 弧度
#define GM_ANGLE2RAD       (0.000767f)   // 8192 对应 2π，即 2π/8192 ≈ 0.000767
#define RPM2RAD_S       (0.104719755f) // RPM -> rad/s
#define PITCH_RC_SCALE  0.0001f
#define YAW_RC_SCALE    0.00005f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
extern float target_pitch;
extern float target_yaw;
extern float pitch_cur;
extern float yaw_cur;
extern float pitch_torque;
extern float yaw_voltage_raw;
extern uint8_t pitch_ctrl_ready;
extern uint8_t yaw_ctrl_ready;
extern uint16_t dm4310_send_id;

// PID变量
PID_t pid_pitch_pos, pid_pitch_vel;
PID_t pid_yaw_pos, pid_yaw_vel;

// DM4310反馈
extern DM4310_Feedback_t dm4310;
extern GM6020_Feedback_t gm6020;

// YAW角度处理
static int16_t yaw_round_cnt = 0;
static uint16_t yaw_last_raw = 0;
static uint8_t yaw_angle_inited = 0;

float pitch_speed_ref;   // Pitch 目标速度 (位置环输出)
float motor_speed_ref;   // 电机端目标速度
extern float pitch_torque;      // 发送力矩
/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Ins */
osThreadId_t InsHandle;
const osThreadAttr_t Ins_attributes = {
  .name = "Ins",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityRealtime,
};
/* Definitions for Dt7_task */
osThreadId_t Dt7_taskHandle;
const osThreadAttr_t Dt7_task_attributes = {
  .name = "Dt7_task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Can_Send_task */
osThreadId_t Can_Send_taskHandle;
const osThreadAttr_t Can_Send_task_attributes = {
  .name = "Can_Send_task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for Ctrl_task */
osThreadId_t Ctrl_taskHandle;
const osThreadAttr_t Ctrl_task_attributes = {
  .name = "Ctrl_task",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
osThreadId_t Remote_Process_Handle;
const osThreadAttr_t Remote_Process_attributes = {
    .name = "Remote_Process",
    .stack_size = 256 * 4,      // 栈大小，根据需要调整
    .priority = (osPriority_t) osPriorityNormal,  // 任务优先级
};
/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void Gimbal_Control(void);
void Remote_Cmd_Update(void);
static void Pitch_Control_Ready_Check(void);
static float Pitch_Torque_Soft_Limit(float torque);
static void Yaw_Control_Ready_Check(void);
//>>>>>>>>>>>>>>>>>>>>>>>>>
/* USER CODE END FunctionPrototypes */
void Remote_Process_Task(void *argument); 
void StartDefaultTask(void *argument);
void InsTask(void *argument);
void Dt7_Task(void *argument);
void Can_Send_Task(void *argument);
void Ctrl_Task(void *argument);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of Ins */
  InsHandle = osThreadNew(InsTask, NULL, &Ins_attributes);

  /* creation of Dt7_task */
  Dt7_taskHandle = osThreadNew(Dt7_Task, NULL, &Dt7_task_attributes);

  /* creation of Can_Send_task */
  Can_Send_taskHandle = osThreadNew(Can_Send_Task, NULL, &Can_Send_task_attributes);

  /* creation of Ctrl_task */
  Ctrl_taskHandle = osThreadNew(Ctrl_Task, NULL, &Ctrl_task_attributes);

  Remote_Process_Handle = osThreadNew(Remote_Process_Task, NULL, &Remote_Process_attributes);
  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_InsTask */
/**
* @brief Function implementing the Ins thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_InsTask */
__weak void InsTask(void *argument)
{
  /* USER CODE BEGIN InsTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END InsTask */
}

/* USER CODE BEGIN Header_Dt7_Task */
/**
* @brief Function implementing the Dt7_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Dt7_Task */
void Dt7_Task(void *argument)
{
  /* USER CODE BEGIN Dt7_Task */
  /* Infinite loop */
  for(;;)
  {
		Remote_Cmd_Update();
    osDelay(1);
  }
  /* USER CODE END Dt7_Task */
}

/* USER CODE BEGIN Header_Can_Send_Task */
/**
* @brief Function implementing the Can_Send_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Can_Send_Task */
void Can_Send_Task(void *argument)
{
  /* USER CODE BEGIN Can_Send_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Can_Send_Task */
}
void Remote_Process_Task(void *argument)
{
    for(;;)
    {
        if (dbus_buf[0] != 0)  // 简单判断是否有新数据
        {
            Remote_Decode();
            
            uint8_t can_tx[8];
            int16_t pitch_cmd = (int16_t)((rc_ctrl.ch1 - 1024) / 10);
            int16_t yaw_cmd   = (int16_t)((rc_ctrl.ch0 - 1024) / 10);
            
            can_tx[0] = pitch_cmd & 0xFF;
            can_tx[1] = (pitch_cmd >> 8) & 0xFF;
            can_tx[2] = yaw_cmd & 0xFF;
            can_tx[3] = (yaw_cmd >> 8) & 0xFF;
            can_tx[4] = rc_ctrl.s1;
            can_tx[5] = rc_ctrl.s2;
            can_tx[6] = 0;
            can_tx[7] = 0;
            
            CAN_Send_Data(REMOTE_CAN_ID, can_tx);
        }
        osDelay(5);  // 5ms 周期
    }
}
/* USER CODE BEGIN Header_Ctrl_Task */
/**
* @brief Function implementing the Ctrl_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Ctrl_Task */
void Ctrl_Task(void *argument)
{
  /* USER CODE BEGIN Ctrl_Task */
	  // ---------- PID 初始化 ----------
  PID_Init(&pid_pitch_pos, 3.0f, 0.0f, 0.0f, 5, 15);   // DM4310 位置环
  PID_Init(&pid_pitch_vel, 0.1f, 0.0f, 0.0f, 1, 5);  // DM4310 速度环
  PID_Init(&pid_yaw_pos, 4.0f, 0.0f, 0.01f, 0, 30);        // GM6020 位置环
  PID_Init(&pid_yaw_vel, 700.0f, 0.0f, 0.0f, 10000, 20000);// GM6020 速度环

  // ---------- 使能电机 ----------
  DM4310_Enable(dm4310_send_id);   // Pitch 轴使能（DM4310）
  /* Infinite loop */
  for(;;)
  {
		//vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(1)); // 1ms 控制周期
    Gimbal_Control();
		osDelay(1);
	}
  /* USER CODE END Ctrl_Task */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
void Gimbal_Control(void)
{
    float gm_angle_raw;
    float gm_speed_rpm;

    // ---------- 1. 安全读取原始反馈 ----------
    taskENTER_CRITICAL();
    float dm_speed = dm4310.velocity;      // rad/s
    gm_speed_rpm = gm6020.speed;           // RPM
    gm_angle_raw = gm6020.angle;           // 0~8191
    taskEXIT_CRITICAL();
    // ---------- 2. 统一转换为弧度 ----------
    pitch_cur = dm4310.position;                        // IMU pitch -> rad
		uint16_t yaw_raw = (uint16_t)gm_angle_raw;
		if (!yaw_angle_inited)
		{
			yaw_last_raw = yaw_raw;
			yaw_round_cnt = 0;
			yaw_angle_inited = 1;
		}
		int16_t yaw_diff = (int16_t)(yaw_raw - yaw_last_raw);
		if (yaw_diff > 4096)
		{
			yaw_round_cnt--;
		}
		else if (yaw_diff < -4096)
		{
			yaw_round_cnt++;
		}
		yaw_last_raw = yaw_raw;
		yaw_cur = ((float)yaw_round_cnt * 8192.0f + (float)yaw_raw) * GM_ANGLE2RAD + YAW_OFFSET_RAD;
		if (!yaw_ctrl_ready)
		{
			target_yaw = yaw_cur;
			PID_Init(&pid_yaw_pos, 10.0f, 0.0f, 0.0f, 0, 320);        // GM6020 位置环
			PID_Init(&pid_yaw_vel, 300.0f, 40.0f, 0.0f, 20000, 25000);// GM6020 速度环
			yaw_ctrl_ready = 1;
		}
		Pitch_Control_Ready_Check();
    if (pitch_ctrl_ready)
    {
	  // ---------- 3. Pitch 轴角度限幅 ----------
    if (target_pitch > PITCH_MAX_RAD)      target_pitch = PITCH_MAX_RAD;
    else if (target_pitch < PITCH_MIN_RAD) target_pitch = PITCH_MIN_RAD;
    // ---------- 4. Pitch 控制（DM4310）----------
    pitch_speed_ref = p_PID_Calc(&pid_pitch_pos, target_pitch, pitch_cur);  // rad/s
    motor_speed_ref = pitch_speed_ref / PITCH_GEAR_RATIO;                   // 电机端目标速度 (rad/s)
    pitch_torque    = v_PID_Calc(&pid_pitch_vel, motor_speed_ref, dm_speed); // N·m
		pitch_torque    = Pitch_Torque_Soft_Limit(pitch_torque);
		uint8_t tx_dm[8];
		//DM4310_Enable(dm4310.id);
		ctrl_dm4310(0, 0, 0, 0, pitch_torque, tx_dm);
    }
    // ---------- 5. Yaw 控制（GM6020）----------
		Yaw_Control_Ready_Check();
		
		if (yaw_ctrl_ready)
    {
		float yaw_speed_ref = v_PID_Calc(&pid_yaw_pos, target_yaw, yaw_cur);//带最短路径
    float yaw_speed_fb = gm_speed_rpm * RPM2RAD_S;
    yaw_voltage_raw = v_PID_Calc(&pid_yaw_vel, yaw_speed_ref, yaw_speed_fb);
    // 电压限幅
    if (yaw_voltage_raw >  25000.0f) yaw_voltage_raw =  25000.0f;
    if (yaw_voltage_raw < -25000.0f) yaw_voltage_raw = -25000.0f;
    int16_t voltage = (int16_t)yaw_voltage_raw;
    // 发送 GM6020 控制指令
    uint8_t tx_gm[8];
    ctrl_gm6020(&voltage, tx_gm);   // 正式控制时启用
//		ctrl_gm6020(0, tx_gm);//测试
}
}		
static void Pitch_Control_Ready_Check(void)
{
    if (!pitch_ctrl_ready)
    {
        target_pitch = pitch_cur;
        PID_Init(&pid_pitch_pos, 3.0f, 0.0f, 0.0f, 5, 15);
        PID_Init(&pid_pitch_vel, 0.1f, 0.0f, 0.0f, 1, 5);
        pitch_ctrl_ready = 1;
    }
}
static void Yaw_Control_Ready_Check(void)
{
    if (!yaw_ctrl_ready)
    {
        target_yaw = yaw_cur;
        PID_Init(&pid_yaw_pos, 10.0f, 0.0f, 0.0f, 0, 320);
        PID_Init(&pid_yaw_vel, 300.0f, 40.0f, 0.0f, 20000, 25000);
        yaw_ctrl_ready = 1;
    }
}

static float Pitch_Torque_Soft_Limit(float torque)
{
    static uint32_t pitch_start_tick = 0;
    static uint8_t pitch_soft_start = 1;
    uint32_t now = HAL_GetTick();
    
    if (pitch_soft_start)
    {
        if (pitch_start_tick == 0)
        {
            pitch_start_tick = now;
        }
        
        uint32_t dt = now - pitch_start_tick;
        if (dt >= 800)
        {
            pitch_soft_start = 0;
            return torque;
        }
        
        float limit = 0.3f + (6.7f * ((float)dt / 800.0f));
        if (torque > limit) torque = limit;
        else if (torque < -limit) torque = -limit;
    }
    return torque;
}
void Remote_Cmd_Update(void)
{
    static uint32_t last_remote_cnt = 0;
	  static uint8_t last_s1 = 0;
    uint32_t cnt;
    int16_t pitch_cmd;
    int16_t yaw_cmd;
    uint8_t s1_now;
    cnt = remote_can_cmd.update_cnt;
    if (cnt == last_remote_cnt)
    {
        return;
    }
    pitch_cmd = remote_can_cmd.pitch_cmd;
    yaw_cmd   = remote_can_cmd.yaw_cmd;
    s1_now    = remote_can_cmd.s1;

    last_remote_cnt = cnt;

	if (s1_now == 1 || s1_now == 2)
	{
    if (pitch_cmd < 30 && pitch_cmd > -30) pitch_cmd = 0;
    if (yaw_cmd   < 60 && yaw_cmd   > -60) yaw_cmd   = 0;

    taskENTER_CRITICAL();
    target_pitch += pitch_cmd * PITCH_RC_SCALE;
		target_yaw += yaw_cmd * YAW_RC_SCALE;
    taskEXIT_CRITICAL();
	}

		if (s1_now != last_s1)
	{
			if (s1_now == 3)
			{
        DM4310_Disable(dm4310_send_id);
        pitch_ctrl_ready = 0;
				yaw_ctrl_ready = 0;
			}
			else if (s1_now == 1 || s1_now == 2)
			{
        DM4310_Enable(dm4310_send_id);
        pitch_ctrl_ready = 0;
				yaw_ctrl_ready = 0;
			}
		 last_s1 = s1_now;
	}
}
/* USER CODE END Application */

