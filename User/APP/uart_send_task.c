/**


  */
#include "uart_send_task.h"

#include <stdio.h>

#include "cmsis_os.h"
#include "vofa.h"
#include "chassis_task.h"
#include "shoot_task.h"
#include "CAN_comm.h"
#include "ws2812.h"
#include "CAN_comm.h"
#include "gimbal_behaviour.h"
#include "vision_task.h"
#include "smc.h"
#include "gimbal_task.h"

#ifndef GIMBAL_YAW_PRBS_ISID_ENABLE
#define GIMBAL_YAW_PRBS_ISID_ENABLE 0
#endif

#ifndef GIMBAL_PITCH_PRBS_ISID_ENABLE
#define GIMBAL_PITCH_PRBS_ISID_ENABLE 0
#endif

#if GIMBAL_YAW_PRBS_ISID_ENABLE || GIMBAL_PITCH_PRBS_ISID_ENABLE
#include "prbs_isid.h"
#endif

#if GIMBAL_YAW_PRBS_ISID_ENABLE
extern PrbsIsid g_yaw_id;
#endif

#if GIMBAL_PITCH_PRBS_ISID_ENABLE
extern PrbsIsid g_pitch_id;
#endif

//VOFA+���ͽṹ��
SEND_Message send_message;
void UART_Send_feedback_update(SEND_Message *sendMessage);

/**
  * @brief          led RGB����
  * @param[in]      pvParameters: NULL
  * @retval         none
  */
void UART_Send_Task(void const * argument)
{
    Can_Control_Yaw_Init(&Can_Control_Yaw, &hfdcan3, 0x301);
    while (1)
    {
          UART_Send_feedback_update(&send_message);
          Can_Control_Yaw_Data_Out_Put(&Can_Control_Yaw);
          vofa_start(&send_message);
        static uint16_t mod = 0;
        mod++;
        if (mod >= 1000)
        {
            Transmission_Init();
            mod = 0;
        }

        osDelay(1);
    }
}


void UART_Send_feedback_update(SEND_Message *sendMessage)
{
    // send_message.v0 = gimbal_control.gimbal_pitch_j4310.dm_gimbal_motor.Control_Torque;
    // send_message.v1 = gimbal_control.gimbal_pitch_j4310.dm_gimbal_motor.K_P;
    // send_message.v2 = gimbal_control.gimbal_pitch_j4310.dm_gimbal_motor.K_D;
    // send_message.v3 = gimbal_control.gimbal_pitch_j4310.dm_gimbal_motor.Control_Omega;
    // send_message.v4 = gimbal_control.gimbal_pitch_j4310.dm_gimbal_motor.Control_Angle;
    // send_message.v5 = gimbal_control.gimbal_pitch_j4310.dm_gimbal_motor.Control_Current;
    // send_message.v6 = gimbal_control.gimbal_pitch_j4310.PID_Omega.Target;
    // send_message.v7 = gimbal_control.gimbal_pitch_j4310.PID_Omega.Now;
    // send_message.v0 = gimbal_control.gimbal_second_yaw_GM6020.GM6020.Rx_Origin.Encoder_Reverse;
    // send_message.v1 = gimbal_control.gimbal_second_yaw_GM6020.relative_angle;
    // send_message.v2 = gimbal_control.gimbal_pitch_j4310.absolute_angle;
    // send_message.v3 = gimbal_control.gimbal_pitch_j4310.absolute_angle_set;
    // send_message.v4 = gimbal_control.gimbal_second_yaw_GM6020.max_absolute_angle;
    // send_message.v5 = gimbal_control.gimbal_second_yaw_GM6020.min_absolute_angle;
    // send_message.v6 = gimbal_control.gimbal_auto_scan.yaw_auto_scan_first_order_filter.out;
    // send_message.v7 = gimbal_control.gimbal_second_yaw_GM6020.absolute_angle_set;
    // send_message.v3 = gimbal_control.gimbal_second_yaw_GM6020.PID_Relative_Angle.Out;
    // send_message.v4 = gimbal_control.gimbal_second_yaw_GM6020.relative_angle_set;
    // send_message.v5 = gimbal_control.gimbal_pitch_j4310.absolute_angle_set;
    // send_message.v6 = gimbal_control.gimbal_second_yaw_GM6020.GM6020.Rx_Data.Now_Omega;
    // send_message.v7 = gimbal_control.gimbal_second_yaw_GM6020.GM6020.Out;
    // send_message.v8 = Math_Modulus_Normalization(
    //     gimbal_control.gimbal_auto_scan.yaw_auto_scan_first_order_filter.out + gimbal_control.gimbal_second_yaw_GM6020.
    //     absolute_angle - gimbal_control.gimbal_second_yaw_GM6020.relative_angle, 2 * PI);
    // send_message.v9 = gimbal_control.gimbal_INS_point->Pitch;
    // send_message.v10 = gimbal_control.gimbal_auto_scan.yaw_center_value;
    // send_message.v11 = fric_move.trigger_motor_control_mode;
    // send_message.v12 = fric_move.trigger_motor_dm_normal.Rx_Data.Now_Omega;
    // send_message.v13 = Can_Referee.Rx_Data_Orign.bullet_heat;
    // send_message.v14 = fric_move.power_heat_flag;
    // send_message.v15 = power_heat_data_t.shooter_id1_17mm_cooling_heat;
    // send_message.v0 = fric_move.trigger_motor_dm_normal.Rx_Data.Now_Angle;
    // send_message.v2 = fric_move.trigger_motor_mode;
    // send_message.v3 = fric_move.trigger_motor_dm_normal.Rx_Data.Now_Omega;
    // send_message.v4 = get_shoot_mode();
    // send_message.v5 = get_shoot_control_mode();
    // send_message.v6 = fric_move.fric_vt13_ctrl->mouse_right;
    // send_message.v7 = robot_state.shooter_cooling_value;
    // send_message.v8 = power_heat_data.shooter_17mm_1_heat;
    //
    // send_message.v9 = robot_state.shooter_heat_limit;
    // sendMessage->v0 = gimbal_control.gimbal_pitch_j4310.dm_gimbal_motor.Rx_Data.Now_Torque;
    // sendMessage->v1 = gimbal_control.gimbal_pitch_j4310.dm_gimbal_motor.Rx_Data.Now_Omega;
    // sendMessage->v2 = gimbal_control.gimbal_pitch_j4310.dm_gimbal_motor.Rx_Data.Now_Angle;
    // sendMessage->v3 = gimbal_control.gimbal_INS_point->Gyro[1];
    // sendMessage->v4 = gimbal_control.gimbal_pitch_j4310.absolute_angle_set;
    // sendMessage->v5 = gimbal_control.gimbal_INS_point->Pitch;
    // sendMessage->v6 = gimbal_control.gimbal_INS_point->Yaw;
    // sendMessage->v7 = Math_Modulus_Normalization(gimbal_control.gimbal_second_yaw_GM6020.theta_prediction,2.0f * PI);
    // sendMessage->v8 = gimbal_control.gimbal_second_yaw_GM6020.theta_prediction;
    // sendMessage->v9 = gimbal_control.gimbal_INS_point->Yaw;
    // sendMessage->v10 = gimbal_control.gimbal_second_yaw_GM6020.theta_prediction - gimbal_control.gimbal_INS_point->Yaw;
    // sendMessage->v11 = Math_Modulus_Normalization(gimbal_control.gimbal_second_yaw_GM6020.theta_prediction,2.0f * PI) - gimbal_control.gimbal_INS_point->Yaw;
    // sendMessage->v12 = gimbal_control.gimbal_pitch_j4310.absolute_angle_set - gimbal_control.gimbal_pitch_j4310.absolute_angle;
    // sendMessage->v13 = fric_move.left_3508.motor.Out;
    // send_message.v14 = gimbal_control.gimbal_pitch_j4310.absolute_angle_set;
    // send_message.v15 = gimbal_control.gimbal_pitch_j4310.absolute_angle;
    // send_message.v13 = gimbal_control.auto_flag;
    // send_message.v14 = fric_move.shoot_vision_control->shoot_command;
    // send_message.v15 = get_behaviour();

    // send_message.v0 = INS.Accel[0];
    // send_message.v1 = INS.Accel[1];
    // send_message.v2 = INS.Accel[2];
    // send_message.v3 = INS.Gyro[0];
    // send_message.v4 = INS.Gyro[1];
    // send_message.v5 = INS.Gyro[2];
    // send_message.v6 = BMI088.Accel[0];
    // send_message.v7 = BMI088.Accel[1];
    // send_message.v8 = BMI088.Accel[2];
    // send_message.v9 = BMI088.Gyro[0];
    // send_message.v10 = BMI088.Gyro[1];
    // send_message.v11 = BMI088.Gyro[2];

    // sendMessage->v0 = vision_ctr_SP.Rx_data.aim_number;
    // send_message.v0 = gimbal_control.gimbal_pitch_j4310.absolute_angle_set;
    // send_message.v1 = gimbal_control.gimbal_INS_point->Pitch;
    // send_message.v2 = -gimbal_control.gimbal_INS_point->Gyro[1];
    // sendMessage->v3 = gimbal_control.gimbal_pitch_j4310.dm_gimbal_motor.Rx_Data.Now_Torque;
    // sendMessage->v4 = gimbal_control.gimbal_vision_point->gimbal_pitch_vel;
    // sendMessage->v5 = gimbal_control.gimbal_pitch_j4310.dm_gimbal_motor.Feedforward_Omega;
    // sendMessage->v6 = gimbal_control.gimbal_vision_point->gimbal_pitch_acc;
    // sendMessage->v7 = gimbal_control.gimbal_pitch_j4310.dm_gimbal_motor.Feedforward_Torque;
#if GIMBAL_PITCH_PRBS_ISID_ENABLE
    send_message.v0 = gimbal_control.gimbal_pitch_j4310.absolute_angle_set;
    send_message.v1 = gimbal_control.gimbal_INS_point->Pitch;
    send_message.v2 = -gimbal_control.gimbal_INS_point->Gyro[1];
    send_message.v3 = gimbal_control.gimbal_pitch_j4310.dm_gimbal_motor.Rx_Data.Now_Angle;
    send_message.v4 = gimbal_control.gimbal_pitch_j4310.dm_gimbal_motor.Rx_Data.Now_Omega;
    send_message.v5 = gimbal_control.gimbal_pitch_j4310.dm_gimbal_motor.Control_Torque;
    send_message.v6 = gimbal_control.gimbal_pitch_j4310.dm_gimbal_motor.Rx_Data.Now_Torque;
    send_message.v7 = g_pitch_id.prbs_nm;
    send_message.v8 = (float)g_pitch_id.state;
    send_message.v9 = (float)g_pitch_id.valid;
    send_message.v10 = (float)g_pitch_id.fail_reason;
    send_message.v11 = g_pitch_id.j_kg_m2;
    send_message.v12 = g_pitch_id.b_nm_s_rad;
    send_message.v13 = g_pitch_id.vaf_percent;
    send_message.v14 = g_pitch_id.nonparam_coherence_mean;
    send_message.v15 = g_pitch_id.frf_match_err_pct;
#elif GIMBAL_YAW_PRBS_ISID_ENABLE
    send_message.v0 = gimbal_control.gimbal_second_yaw_GM6020.absolute_angle_set;
    send_message.v1 = gimbal_control.gimbal_INS_point->Yaw;
    send_message.v2 = gimbal_control.gimbal_INS_point->Gyro[2];
    send_message.v3 = gimbal_control.gimbal_second_yaw_GM6020.GM6020.Rx_Data.Now_Angle;
    send_message.v4 = gimbal_control.gimbal_second_yaw_GM6020.GM6020.Rx_Data.Now_Omega;
    send_message.v5 = gimbal_control.gimbal_second_yaw_GM6020.GM6020.Out;
    send_message.v6 = gimbal_control.gimbal_second_yaw_GM6020.GM6020.Out / GM6020_Current_To_Out * 0.741f;
    send_message.v7 = g_yaw_id.prbs_nm;
    send_message.v8 = (float)g_yaw_id.state;
    send_message.v9 = (float)g_yaw_id.valid;
    send_message.v10 = (float)g_yaw_id.fail_reason;
    send_message.v11 = g_yaw_id.j_kg_m2;
    send_message.v12 = g_yaw_id.b_nm_s_rad;
    send_message.v13 = g_yaw_id.vaf_percent;
    send_message.v14 = g_yaw_id.nonparam_coherence_mean;
    send_message.v15 = g_yaw_id.frf_match_err_pct;
#else
    send_message.v0 = gimbal_control.gimbal_pitch_j4310.absolute_angle_set;
    send_message.v1 = gimbal_control.gimbal_INS_point->Pitch;
    send_message.v2 = -gimbal_control.gimbal_INS_point->Gyro[1];
    send_message.v3 = gimbal_control.gimbal_pitch_j4310.dm_gimbal_motor.Control_Torque;
    send_message.v4 = gimbal_control.gimbal_pitch_j4310.dm_gimbal_motor.Rx_Data.Now_Torque;
    send_message.v5 = gimbal_control.gimbal_second_yaw_GM6020.absolute_angle_set;
    send_message.v6 = gimbal_control.gimbal_INS_point->Yaw;
    send_message.v7 = gimbal_control.gimbal_INS_point->Gyro[2];
    send_message.v8 = gimbal_control.gimbal_second_yaw_GM6020.GM6020.Out;
    send_message.v9 = gimbal_control.gimbal_second_yaw_GM6020.absolute_angle_set - gimbal_control.gimbal_INS_point->Yaw;
    send_message.v10 = gimbal_control.gimbal_pitch_j4310.absolute_angle_set - gimbal_control.gimbal_INS_point->Pitch;
    send_message.v11 = 0.0f;
    send_message.v12 = 0.0f;
    send_message.v13 = 0.0f;
    send_message.v14 = 0.0f;
    send_message.v15 = 0.0f;
#endif
}


