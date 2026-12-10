/**
  ******************************************************************************
  * @file           : Can_Comm_Task.c
  * @author         : ming
  * @brief          : None
  * @attention      : None
  * @date           : 2026/1/30
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "Can_Comm_Task.h"
#include "gimbal_task.h"
#include "task.h"
/* Define --------------------------------------------------------------------*/

/* Enum ----------------------------------------------------------------------*/

/* Variable && Struct --------------------------------------------------------*/

/* Function Declaration ------------------------------------------------------*/
/* Function ------------------------------------------------------------------*/


void Can_Comm_Task(void const *pvParameters)
{
    vTaskDelay(CAN_COMM_TASK_INIT_TIME);
    Can_Control_Yaw_Init(&Can_Control_Yaw, &hfdcan3, 0x301);
    while (1)
    {
        Can_Control_Yaw_Data_Out_Put(&Can_Control_Yaw);
        osDelay(CAN_COMM_TASK_TIME);
    }
}

