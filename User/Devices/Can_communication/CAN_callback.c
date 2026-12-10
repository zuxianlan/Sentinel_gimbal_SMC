#include "CAN_callback.h"

/**
 * @brief FDCAN1报文回调函数
 *
 * @param Rx_Buffer FDCAN接收的信息结构体
 */
void CAN_Motor_Call_Back_FDCAN1(Struct_CAN_Rx_Buffer* Rx_Buffer)
{
    switch (Rx_Buffer->Header.Identifier)
    {
        case(0x201):
            {
                Motor_C620_CAN_RxCpltCallback(&fric_move.left_3508.motor, Rx_Buffer->Data);
                break;
            }
        case(0x202):
            {
                Motor_C620_CAN_RxCpltCallback(&fric_move.right_3508.motor, Rx_Buffer->Data);
                break;
            }
        case (0x205):
            {
                Motor_GM6020_CAN_RxCpltCallback(&gimbal_control.gimbal_second_yaw_GM6020.GM6020,
                                                Rx_Buffer->Data);
                break;
            }
    }
}

/**
 * @brief FDCAN2报文回调函数
 *
 * @param Rx_Buffer FDCAN接收的信息结构体
 */
void CAN_Motor_Call_Back_FDCAN2(Struct_CAN_Rx_Buffer* Rx_Buffer)
{
    switch (Rx_Buffer->Header.Identifier)
    {
        // case (0x305):
        //     {
        //         Motor_DM_1_To_4_CAN_RxCpltCallback(&gimbal_control.gimbal_pitch_j4310.dm_gimbal_1_To_4motor,
        //                                            Rx_Buffer->Data);
        //         break;
        //     }
        case (0x11):
            Motor_DM_Normal_CAN_RxCpltCallback(&gimbal_control.gimbal_pitch_j4310.dm_gimbal_motor, Rx_Buffer->Data);
            break;
        case (0x33):
            Motor_DM_Normal_CAN_RxCpltCallback(&fric_move.trigger_motor_dm_normal, Rx_Buffer->Data);
            break;
    }
}

/**
 * @brief FDCAN3报文回调函数
 *
 * @param Rx_Buffer FDCAN接收的信息结构体
 */
void CAN_Motor_Call_Back_FDCAN3(Struct_CAN_Rx_Buffer* Rx_Buffer)
{
    switch (Rx_Buffer->Header.Identifier)
    {
        // case(0x207):
        //     {
        //         Motor_C610_CAN_RxCpltCallback(&fric_move.trigger_motor, Rx_Buffer->Data);
        //         break;
        //     }
        case (0x220):
            {
                Can_Receive_Solution(&can_comm, Rx_Buffer->Data);
                break;
            }
        case(0x230):
            {
                Can_Chassis_Speed_Solution(&can_speed, Rx_Buffer->Data);
                break;
            }
        case (0x209):
            {
                Can_Refree_Receive_Solution(&Can_Referee, Rx_Buffer->Data);
                break;
            }
        case (0x305):
            {
                Motor_DM_1_To_4_CAN_RxCpltCallback(&gimbal_control.gimbal_second_yaw_GM6020.dm_gimbal_1_To_4motor,
                                                   Rx_Buffer->Data);
                break;
            }
        case(0x307):
            {
                Motor_DM_1_To_4_CAN_RxCpltCallback(&fric_move.trigger_motor_dm_1_to_4, Rx_Buffer->Data);
                break;
            }
    }
}
