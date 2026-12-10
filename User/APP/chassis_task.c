/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       chassis.c/h
  * @brief      chassis control task,
  *             底盘控制任务
  * @note       
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. done
  *  V1.1.0     Nov-11-2019     RM              1. add chassis power control
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */
#include "chassis_task.h"
#include "chassis_behaviour.h"

#include "cmsis_os.h"

#include "arm_math.h"
#include "PID_Control.h"
#include "remote_control.h"
#include "CAN_receive.h"

#include "ins_task.h"
#include "referee.h"
#include "bsp_usart.h"
#include "can_comm.h"
#include "vofa.h"

int anglesr;
#define rc_deadband_limit(input, output, dealine)        \
    {                                                    \
        if ((input) > (dealine) || (input) < -(dealine)) \
        {                                                \
            (output) = (input);                          \
        }                                                \
        else                                             \
        {                                                \
            (output) = 0;                                \
        }                                                \
    }


#if INCLUDE_uxTaskGetStackHighWaterMark
uint32_t chassis_high_water;
#endif
//底盘运动数据
chassis_move_t chassis_move;
//VOFA+发送结构体
SEND_Message send_message_1;


extern gimbal_control_t gimbal_control;


/**
  * @brief          底盘任务，间隔 CHASSIS_CONTROL_TIME_MS 2ms
  * @param[in]      pvParameters: 空
  * @retval         none
  */
void chassis_task(void)
{
    //空闲一段时间
    vTaskDelay(CHASSIS_TASK_INIT_TIME);


    while (1)
    {

        //系统延时
        osDelay(1);
    }
}








