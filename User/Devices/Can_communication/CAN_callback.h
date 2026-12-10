#ifndef CAN_CALLBACK_H__
#define CAN_CALLBACK_H__
 
 
#include "main.h"
#include "motor_dji.h"
#include "motor_dm.h"
#include "chassis_task.h"
#include "gimbal_task.h"
#include "shoot_task.h"
#include "CAN_callback.h"
#include "CAN_comm.h"
#include "DM_imu.h"


void CAN_Motor_Call_Back_FDCAN1(Struct_CAN_Rx_Buffer *Rx_Buffer);
void CAN_Motor_Call_Back_FDCAN2(Struct_CAN_Rx_Buffer *Rx_Buffer);
void CAN_Motor_Call_Back_FDCAN3(Struct_CAN_Rx_Buffer *Rx_Buffer);

#endif
