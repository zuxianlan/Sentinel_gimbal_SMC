/**
 * @file can_comm.h
 * @author yuanluochen
 * @brief 多设备通信模块，主要用于控制板之间的通信，使用can总线实现，基于数组实现
 * @version 0.1
 * @date 2023-09-17
 *
 * @copyright Copyright (c) 2023
 *
 */
#ifndef CAN_PACKEET_CONNECTION_H
#define CAN_PACKEET_CONNECTION_H

#include "struct_typedef.h"
#include "main.h"
#include "CAN_receive.h"
#include "vision_task.h"

//最大传输数据量 unit byte
#define CAN_COMM_MAX_BUFSIZE 60
//校验数据量 unit byte, 保存帧头帧尾 + + 数据长度位 + crc校验和
#define CAN_COMM_OFFSET_BUFSIZE 4

//帧头
#define CAN_COMM_HEADER 0X73
//帧尾
#define CAN_COMM_TAIL 0x65

//can设备单次发送最大值
#define CAN_COMM_SINGLE_TRANSMIT_MAX_SIZE 8
//can通信队列容量
#define CAN_COMM_QUEUE_CAPACITY 11

typedef struct __attribute__((packed))
{
    //遥控器控制数据
    uint16_t rotory_sw;
    uint16_t ch_3;
    uint16_t ch_4;
    char sw_1 : 2;
    char sw_2 : 2;
    char sw_3 : 2;
    char sw_4 : 2;
    //uint8_t scan_range;
    uint8_t through_flag;
}Can_Control_Rx_Data_t;

typedef struct
{
    // 绑定的CAN
    Struct_CAN_Manage_Object *Can_Manage_Object;
    // 接收ID
    uint16_t CAN_Rx_ID;
    // 发送ID
    uint16_t CAN_Tx_ID;
    // 发送缓存区
    uint8_t *Tx_Data;

    //对外接口
    Can_Control_Rx_Data_t Rx_Data;

}Can_Control_Data_t;

typedef struct __attribute__((packed))
{
    int16_t Now_Velocity_X;            // 当前速度X
    int16_t Now_Velocity_Y;            // 当前速度Y
    int16_t game_progress;             //
    int16_t big_yaw_yaw;//projectile_allowance;
}Can_Chassis_Speed_Rx_Data_t;

typedef struct {
    // 绑定的CAN
    Struct_CAN_Manage_Object *Can_Manage_Object;
    // 接收ID
    uint16_t CAN_Rx_ID;
    // 发送ID
    uint16_t CAN_Tx_ID;
    // 发送缓存区
    uint8_t *Tx_Data;

    Can_Chassis_Speed_Rx_Data_t Rx_Data;
}Can_Chassis_Speed_Data_t;

typedef struct __attribute__((packed))
{
    //裁判系统数据
    uint8_t id;
    int16_t bullet_speed;
    uint16_t bullet_heat;
    uint16_t shoot_heat_limit;
    uint8_t shooter_barrel_cooling_value;
}Can_Referee_Rx_Orign_Data_t;

typedef struct __attribute__((packed))
{
    //裁判系统数据
    uint8_t id;
    float bullet_speed;
    uint16_t bullet_heat;
    uint16_t shoot_heat_limit;
    uint8_t shooter_barrel_cooling_value;
}Can_Referee_Rx_Data_t;

typedef struct
{
    // 绑定的CAN
    Struct_CAN_Manage_Object *Can_Manage_Object;
    // 接收ID
    uint16_t CAN_Rx_ID;
    // 发送ID
    uint16_t CAN_Tx_ID;
    // 发送缓存区
    uint8_t *Tx_Data;

    //对外接口
    Can_Referee_Rx_Orign_Data_t Rx_Data_Orign;
    Can_Referee_Rx_Data_t Rx_Data;

}Can_Referee_Data_t;

typedef struct __attribute__((packed))
{
    int16_t angle;
    uint8_t fire_flag : 1;
    uint8_t back_flag : 2;
    uint8_t auto_flag : 1;
    uint8_t attack : 4;
    int16_t distance;
    uint16_t key;
}Can_Control_Yaw_Tx_Data_t; 

typedef struct
{
    // 绑定的CAN
    Struct_CAN_Manage_Object *Can_Manage_Object;
    // 接收ID
    uint16_t CAN_Rx_ID;
    // 发送ID
    uint16_t CAN_Tx_ID;
    // 发送缓存区
    uint8_t *Tx_Data;

    // 发送内容
    Can_Control_Yaw_Tx_Data_t Can_Control_Yaw_Tx_Data;

}Can_Control_Yaw_t;



extern Can_Control_Data_t can_comm;
extern Can_Chassis_Speed_Data_t can_speed;
extern Can_Referee_Data_t Can_Referee;
extern Can_Control_Yaw_t Can_Control_Yaw;
// extern vision_ctr_t vision_ctr;

void Can_Receive_Solution(Can_Control_Data_t *can_comm, uint8_t *Rx_Data);
void Can_Refree_Receive_Solution(Can_Referee_Data_t *can_comm, uint8_t *Rx_Data);
void Can_Chassis_Speed_Solution(Can_Chassis_Speed_Data_t *can_comm, uint8_t *Rx_Data);
void Can_Control_Data_Init(Can_Control_Data_t *Can_Control_Data, FDCAN_HandleTypeDef *hdfcan, uint16_t __CAN_Tx_ID);
void Can_Referee_Data_Init(Can_Referee_Data_t *Can_Referee_Data, FDCAN_HandleTypeDef *hdfcan, uint16_t __CAN_Tx_ID);
void Can_Chassis_Speed_Data_Init(Can_Chassis_Speed_Data_t *Can_Chassis_Speed_Data, FDCAN_HandleTypeDef *hdfcan, uint16_t __CAN_Tx_ID);

void Can_Control_Yaw_Init(Can_Control_Yaw_t *Can_Control_Yaw_Data, FDCAN_HandleTypeDef *hdfcan, uint16_t __CAN_Tx_ID);
void Can_Control_Yaw_Data_Out_Put(Can_Control_Yaw_t *Can_Control_Yaw);


#endif // !CAN_PACKEET_CONNECTION_H
