/**
 * @file can_comm.c
 * @author yuanluochen,CHR
 * @brief 多设备通信模块，主要用于控制板之间的通信，使用can总线实现
 * @version 0.1
 * @date 2023-09-17
 *
 * @copyright Copyright (c) 2023
 *
 */
#include "CAN_comm.h"
#include "main.h"
#include "fdcan.h"
#include "remote_control.h"
#include <string.h>
#include <stdlib.h>
#include "gimbal_task.h"
#include "vision_task.h"

Can_Control_Data_t can_comm;
Can_Chassis_Speed_Data_t can_speed;
Can_Referee_Data_t Can_Referee;
Can_Control_Yaw_t Can_Control_Yaw;

void Can_Receive_Solution(Can_Control_Data_t *can_comm, uint8_t *Rx_Data)
{
    Can_Control_Rx_Data_t *tmp_buff = (Can_Control_Rx_Data_t *) can_comm->Can_Manage_Object->Rx_Buffer.Data;

    can_comm->Rx_Data.rotory_sw = tmp_buff->rotory_sw;
    can_comm->Rx_Data.ch_3 = tmp_buff->ch_3;
    can_comm->Rx_Data.ch_4 = tmp_buff->ch_4;
    can_comm->Rx_Data.sw_1 = tmp_buff->sw_1;
    can_comm->Rx_Data.sw_2 = tmp_buff->sw_2;
    can_comm->Rx_Data.sw_3 = tmp_buff->sw_3;
    can_comm->Rx_Data.sw_4 = tmp_buff->sw_4;
    can_comm->Rx_Data.through_flag = tmp_buff->through_flag;

    rc_ctrl.RC.rotory_sw[1] = 1.0f;
    rc_ctrl.RC.rotory_sw[2] = can_comm->Rx_Data.rotory_sw / 10000.0f;
    rc_ctrl.RC.ch[3] = (float)(can_comm->Rx_Data.ch_3) / 10000.0f - 2;
    rc_ctrl.RC.ch[4] = (float)(can_comm->Rx_Data.ch_4) / 10000.0f - 2;
    rc_ctrl.RC.sw[1] = can_comm->Rx_Data.sw_1;
    rc_ctrl.RC.sw[2] = can_comm->Rx_Data.sw_2;
    rc_ctrl.RC.sw[3] = can_comm->Rx_Data.sw_3;
    rc_ctrl.RC.sw[4] = can_comm->Rx_Data.sw_4;


}

void Can_Chassis_Speed_Solution(Can_Chassis_Speed_Data_t *can_comm, uint8_t *Rx_Data)
{
    Can_Chassis_Speed_Rx_Data_t *tmp_buff = (Can_Chassis_Speed_Rx_Data_t *) can_comm->Can_Manage_Object->Rx_Buffer.Data;

    can_comm->Rx_Data.game_progress = tmp_buff->game_progress;
    can_comm->Rx_Data.Now_Velocity_X = tmp_buff->Now_Velocity_X;
    can_comm->Rx_Data.Now_Velocity_Y = tmp_buff->Now_Velocity_Y;
    can_comm->Rx_Data.big_yaw_yaw = tmp_buff->big_yaw_yaw;


}

void Can_Refree_Receive_Solution(Can_Referee_Data_t *can_comm, uint8_t *Rx_Data)
{
    Can_Referee_Rx_Orign_Data_t *tmp_buff = (Can_Referee_Rx_Orign_Data_t *) can_comm->Can_Manage_Object->Rx_Buffer.Data;

    can_comm->Rx_Data_Orign.bullet_speed = tmp_buff->bullet_speed;
    can_comm->Rx_Data_Orign.id = tmp_buff->id;
    can_comm->Rx_Data_Orign.bullet_heat = tmp_buff->bullet_heat;
    can_comm->Rx_Data_Orign.shoot_heat_limit = tmp_buff->shoot_heat_limit;
    can_comm->Rx_Data_Orign.shooter_barrel_cooling_value = tmp_buff->shooter_barrel_cooling_value;

    can_comm->Rx_Data.bullet_speed = (float)tmp_buff->bullet_speed / 1000.0f;
    can_comm->Rx_Data.id = tmp_buff->id;
    can_comm->Rx_Data.shoot_heat_limit = tmp_buff->shoot_heat_limit;
    can_comm->Rx_Data.bullet_heat = tmp_buff->bullet_heat / 100;
    can_comm->Rx_Data.shooter_barrel_cooling_value = tmp_buff->shooter_barrel_cooling_value;

    power_heat_data.shooter_17mm_1_heat = can_comm->Rx_Data.bullet_heat;
    robot_state.shooter_cooling_value = can_comm->Rx_Data.shooter_barrel_cooling_value;
    robot_state.shooter_heat_limit = can_comm->Rx_Data.shoot_heat_limit;

    shoot_data.initial_speed = can_comm->Rx_Data.bullet_speed;
    robot_state.robot_id = can_comm->Rx_Data.id;
}

void Can_Chassis_Speed_Data_Init(Can_Chassis_Speed_Data_t *Can_Chassis_Speed_Data, FDCAN_HandleTypeDef *hdfcan, uint16_t __CAN_Tx_ID)
{
    if(hdfcan->Instance == FDCAN1)
    {
        Can_Chassis_Speed_Data->Can_Manage_Object = &CAN1_Manage_Object;
    }
    else if(hdfcan->Instance == FDCAN2)
    {
        Can_Chassis_Speed_Data->Can_Manage_Object = &CAN2_Manage_Object;
    }
    else if(hdfcan->Instance == FDCAN3)
    {
        Can_Chassis_Speed_Data->Can_Manage_Object = &CAN3_Manage_Object;
    }

    Can_Chassis_Speed_Data->CAN_Tx_ID = __CAN_Tx_ID;
}

void Can_Control_Data_Init(Can_Control_Data_t *Can_Control_Data, FDCAN_HandleTypeDef *hdfcan, uint16_t __CAN_Tx_ID)
{
    if(hdfcan->Instance == FDCAN1)
    {
        Can_Control_Data->Can_Manage_Object = &CAN1_Manage_Object;
    }
    else if(hdfcan->Instance == FDCAN2)
    {
        Can_Control_Data->Can_Manage_Object = &CAN2_Manage_Object;
    }
    else if(hdfcan->Instance == FDCAN3)
    {
        Can_Control_Data->Can_Manage_Object = &CAN3_Manage_Object;
    }

    Can_Control_Data->CAN_Tx_ID = __CAN_Tx_ID;
}

void Can_Referee_Data_Init(Can_Referee_Data_t *Can_Referee_Data, FDCAN_HandleTypeDef *hdfcan, uint16_t __CAN_Tx_ID)
{
    if(hdfcan->Instance == FDCAN1)
    {
        Can_Referee_Data->Can_Manage_Object = &CAN1_Manage_Object;
    }
    else if(hdfcan->Instance == FDCAN2)
    {
        Can_Referee_Data->Can_Manage_Object = &CAN2_Manage_Object;
    }
    else if(hdfcan->Instance == FDCAN3)
    {
        Can_Referee_Data->Can_Manage_Object = &CAN3_Manage_Object;
    }

    Can_Referee_Data->CAN_Tx_ID = __CAN_Tx_ID;
}

void Can_Control_Yaw_Init(Can_Control_Yaw_t *Can_Control_Yaw_Data, FDCAN_HandleTypeDef *hdfcan, uint16_t __CAN_Tx_ID)
{
    if(hdfcan->Instance == FDCAN1)
    {
        Can_Control_Yaw_Data->Can_Manage_Object = &CAN1_Manage_Object;
    }
    else if(hdfcan->Instance == FDCAN2)
    {
        Can_Control_Yaw_Data->Can_Manage_Object = &CAN2_Manage_Object;
    }
    else if(hdfcan->Instance == FDCAN3)
    {
        Can_Control_Yaw_Data->Can_Manage_Object = &CAN3_Manage_Object;
    }

    Can_Control_Yaw_Data->CAN_Tx_ID = __CAN_Tx_ID;
    Can_Control_Yaw_Data->Tx_Data = CAN_Control_Yaw_Tx_Data;
}

void Can_Control_Yaw_Data_Out_Put(Can_Control_Yaw_t *Can_Control_Yaw)
{
    Can_Control_Yaw_Tx_Data_t *tmp_buff = (Can_Control_Yaw_Tx_Data_t *)Can_Control_Yaw->Tx_Data;
    tmp_buff->angle = gimbal_control.gimbal_second_yaw_GM6020.relative_angle * 1000;
    tmp_buff->fire_flag = judge_appear_target_any();
    tmp_buff->back_flag = judge_appear_target_back();
    tmp_buff->auto_flag = gimbal_control.gimbal_vt13_ctrl->mouse_right;
    tmp_buff->attack = vision_ctr_SP.Rx_data.aim_number;
    tmp_buff->distance = vision_ctr_SP.Rx_data.distance * 100;
    tmp_buff->key = gimbal_control.gimbal_vt13_ctrl->key;
    CAN_Send_Data(Can_Control_Yaw->Can_Manage_Object->CAN_Handler, Can_Control_Yaw->CAN_Tx_ID, Can_Control_Yaw->Tx_Data, 8);
}
