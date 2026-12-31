// /**
//   *********************************************************************
//   * @file      ins_task.c/h
//   * @brief     该任务是用mahony方法获取机体姿态
//   * @note
//   * @history
//   *
//   @verbatim
//   ==============================================================================
//
//   ==============================================================================
//   @endverbatim
//   *********************************************************************
//   */
//
//
// #include "ins_task.h"
// #include "controller.h"
// #include "QuaternionEKF.h"
// #include "bsp_PWM.h"
// #include "mahony_filter.h"
//
// INS_t INS;
// #define RAD_TO_DEG 57.29577951308232f
// static float beta;
// static float sampleFreq;
// static float q0, q1, q2, q3;
//
// static float P_roll, Q_roll, R_roll, angle_estimate_roll, bias_estimate_roll;
// static float P_pitch, Q_pitch, R_pitch, angle_estimate_pitch, bias_estimate_pitch;
// static float P_yaw, Q_yaw, R_yaw, angle_estimate_yaw, bias_estimate_yaw;
//
// struct MAHONY_FILTER_t mahony;
// Axis3f Gyro, Accel;
// float gravity[3] = {0,
//                     0,
//                     9.81f};
//
// uint32_t INS_DWT_Count = 0;
// float ins_dt = 0.0f;
// float ins_time;
// int stop_time;
//
// const float xb[3] = {1, 0, 0};
// const float yb[3] = {0, 1, 0};
// const float zb[3] = {0, 0, 1};
//
// static float dt = 0, t = 0;
// uint8_t ins_debug_mode = 0;
// float RefTemp = 40;
//
// void INS_Init(void)
// {
//     MadgwickAHRS_Init(20, 10000);
//     mahony_init(&mahony, 1.0f, 0.0f, 0.001f);
//     INS.AccelLPF = 0.0089f;
//     IMU_QuaternionEKF_Init(10, 0.001, 10000000, 1, 0);
//
//     DM_imu_Init(&DM_imu, &hfdcan2, 0x01,0x11);
//
//     INS.DM_imu = get_DM_imu_point();
// }
//
// void INS_task(void)
// {
//     INS_Init();
//
//     while (1)
//     {
//         ins_dt = DWT_GetDeltaT(&INS_DWT_Count);
//
//         mahony.dt = ins_dt;
//
//         BMI088_Read(&BMI088);
//
//         INS.Accel[X] = BMI088.Accel[X];
//         INS.Accel[Y] = BMI088.Accel[Y];
//         INS.Accel[Z] = BMI088.Accel[Z];
//         // Accel.x = BMI088.Accel[0];
//         // Accel.y = BMI088.Accel[1];
//         // Accel.z = BMI088.Accel[2];
//         Accel.x = -BMI088.Accel[0];
//         Accel.y = -BMI088.Accel[1];
//         Accel.z = BMI088.Accel[2];
//         INS.Gyro[X] = BMI088.Gyro[X];
//         INS.Gyro[Y] = BMI088.Gyro[Y];
//         INS.Gyro[Z] = BMI088.Gyro[Z];
//         Gyro.x = -BMI088.Gyro[0];
//         Gyro.y = -BMI088.Gyro[1];
//         Gyro.z = BMI088.Gyro[2];
//
//         mahony_input(&mahony, Gyro, Accel);
//         mahony_update(&mahony);
//         mahony_output(&mahony);
//         RotationMatrix_update(&mahony);
//
//         INS.q[0] = mahony.q0;
//         INS.q[1] = mahony.q1;
//         INS.q[2] = mahony.q2;
//         INS.q[3] = mahony.q3;
//
//         // 将重力从导航坐标系n转换到机体系b,随后根据加速度计数据计算运动加速度
//         float gravity_b[3];
//         EarthFrameToBodyFrame(gravity, gravity_b, INS.q);
//         for (uint8_t i = 0; i < 3; i++) // 同样过一个低通滤波
//         {
//             INS.MotionAccel_b[i] = (INS.Accel[i] - gravity_b[i]) * ins_dt / (INS.AccelLPF + ins_dt) + INS.MotionAccel_b[i] * INS.AccelLPF / (INS.AccelLPF + ins_dt);
//             //			INS.MotionAccel_b[i] = (INS.Accel[i] ) * dt / (INS.AccelLPF + dt)
//             //														+ INS.MotionAccel_b[i] * INS.AccelLPF / (INS.AccelLPF + dt);
//         }
//         BodyFrameToEarthFrame(INS.MotionAccel_b, INS.MotionAccel_n, INS.q); // 转换回导航系n
//
//         //死区处理
//         if (fabsf(INS.MotionAccel_n[0]) < 0.02f)
//         {
//             INS.MotionAccel_n[0] = 0.0f;    //x轴
//         }
//         if (fabsf(INS.MotionAccel_n[1]) < 0.02f)
//         {
//             INS.MotionAccel_n[1] = 0.0f;    //y轴
//         }
//         if (fabsf(INS.MotionAccel_n[2]) < 0.04f)
//         {
//             INS.MotionAccel_n[2] = 0.0f;//z轴
//             stop_time++;
//         }
//         //		if(stop_time>10)
//         //		{//静止10ms
//         //		  stop_time=0;
//         //			INS.v_n=0.0f;
//         //		}
//
//         if (ins_time > 3000.0f)
//         {
//             INS.v_n = INS.v_n + INS.MotionAccel_n[1] * 0.001f;
//             INS.x_n = INS.x_n + INS.v_n * 0.001f;
//             INS.ins_flag = 1;//四元数基本收敛，加速度也基本收敛，可以开始底盘任务
//             // 获取最终数据
//             INS.Roll = mahony.roll;
//             INS.Pitch = mahony.pitch;
//             INS.Yaw = mahony.yaw;
//
//             //INS.YawTotalAngle=INS.YawTotalAngle+INS.Gyro[2]*0.001f;
//
//             if (INS.Yaw - INS.YawAngleLast > 3.1415926f)
//             {
//                 INS.YawRoundCount--;
//             }
//             else if (INS.Yaw - INS.YawAngleLast < -3.1415926f)
//             {
//                 INS.YawRoundCount++;
//             }
//             INS.YawTotalAngle = 6.283f * INS.YawRoundCount + INS.Yaw;
//             INS.YawAngleLast = INS.Yaw;
//         }
//         else
//         {
//             ins_time++;
//         }
//
//         MadgwickAHRS_UpdateIMU(INS.Gyro[X], INS.Gyro[Y], INS.Gyro[Z], INS.Accel[X], INS.Accel[Y], INS.Accel[Z]);
//         MadgwickAHRS_GetQuaternion(&q0, &q1, &q2, &q3);
//
//
//         //************************王工ekf**************************//
//         // static uint32_t count = 0;
//         // const float gravity[3] = {0, 0, 9.7985f};
//         // dt = DWT_GetDeltaT(&INS_DWT_Count);
//         // t += dt;
//         //
//         // // ins update
//         // if ((count % 1) == 0)
//         // {
//         //     BMI088_Read(&BMI088);
//         //
//         //     INS.Accel[X] = BMI088.Accel[X];
//         //     INS.Accel[Y] = BMI088.Accel[Y];
//         //     INS.Accel[Z] = BMI088.Accel[Z];
//         //     INS.Gyro[X] = BMI088.Gyro[X];
//         //     INS.Gyro[Y] = BMI088.Gyro[Y];
//         //     INS.Gyro[Z] = BMI088.Gyro[Z];
//         //
//         //     // 计算重力加速度矢量和b系的XY两轴的夹??,??用作功能扩展,本demo暂时没用
//         //     INS.atanxz = -atan2f(INS.Accel[X], INS.Accel[Z]) * 180 / PI;
//         //     INS.atanyz = atan2f(INS.Accel[Y], INS.Accel[Z]) * 180 / PI;
//         //
//         //     // 核心函数,EKF更新四元??
//         //     IMU_QuaternionEKF_Update(INS.Gyro[X], INS.Gyro[Y], INS.Gyro[Z], INS.Accel[X], INS.Accel[Y], INS.Accel[Z], dt);
//         //
//         //     memcpy(INS.q, QEKF_INS.q, sizeof(QEKF_INS.q));
//         //
//         //     // 机体系基向量??换到导航坐标系，??例选取??性系为???航??
//         //     BodyFrameToEarthFrame(xb, INS.xn, INS.q);
//         //     BodyFrameToEarthFrame(yb, INS.yn, INS.q);
//         //     BodyFrameToEarthFrame(zb, INS.zn, INS.q);
//         //
//         //     // 将重力从导航坐标系n??换到机体系b,随后根据加速度计数??计算运动加速度
//         //     float gravity_b[3];
//         //     EarthFrameToBodyFrame(gravity, gravity_b, INS.q);
//         //     for (uint8_t i = 0; i < 3; i++) // 同样过一??低通滤??
//         //     {
//         //         INS.MotionAccel_b[i] = (INS.Accel[i] - gravity_b[i]) * dt / (INS.AccelLPF + dt) + INS.MotionAccel_b[i] * INS.AccelLPF / (INS.AccelLPF + dt);
//         //     }
//         //     BodyFrameToEarthFrame(INS.MotionAccel_b, INS.MotionAccel_n, INS.q); // ??换回导航系n
//         //
//         //     // 获取最终数值
//         //     INS.Yaw = QEKF_INS.Yaw * ANGLE_TO_RADIAN;
//         //     INS.Pitch = QEKF_INS.Pitch * ANGLE_TO_RADIAN;
//         //     INS.Roll = QEKF_INS.Roll * ANGLE_TO_RADIAN;
//         //     INS.YawTotalAngle = QEKF_INS.YawTotalAngle * ANGLE_TO_RADIAN;
//         // }
//         //
//         // // temperature control
//         // if ((count % 2) == 0)
//         // {
//         //     // 500hz
//         //     // IMU_Temperature_Ctrl();
//         // }
//         //
//         // if ((count % 1000) == 0)
//         // {
//         //     // 200hz
//         // }
//         //
//         // count++;
//
//         osDelay(1);
//     }
// }
//
//
// /**
//  * @brief          Transform 3dvector from BodyFrame to EarthFrame
//  * @param[1]       vector in BodyFrame
//  * @param[2]       vector in EarthFrame
//  * @param[3]       quaternion
//  */
// void BodyFrameToEarthFrame(const float *vecBF, float *vecEF, float *q)
// {
//     vecEF[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * vecBF[0] + (q[1] * q[2] - q[0] * q[3]) * vecBF[1] + (q[1] * q[3] + q[0] * q[2]) * vecBF[2]);
//
//     vecEF[1] = 2.0f * ((q[1] * q[2] + q[0] * q[3]) * vecBF[0] + (0.5f - q[1] * q[1] - q[3] * q[3]) * vecBF[1] + (q[2] * q[3] - q[0] * q[1]) * vecBF[2]);
//
//     vecEF[2] = 2.0f * ((q[1] * q[3] - q[0] * q[2]) * vecBF[0] + (q[2] * q[3] + q[0] * q[1]) * vecBF[1] + (0.5f - q[1] * q[1] - q[2] * q[2]) * vecBF[2]);
// }
//
// /**
//  * @brief          Transform 3dvector from EarthFrame to BodyFrame
//  * @param[1]       vector in EarthFrame
//  * @param[2]       vector in BodyFrame
//  * @param[3]       quaternion
//  */
// void EarthFrameToBodyFrame(const float *vecEF, float *vecBF, float *q)
// {
//     vecBF[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * vecEF[0] + (q[1] * q[2] + q[0] * q[3]) * vecEF[1] + (q[1] * q[3] - q[0] * q[2]) * vecEF[2]);
//
//     vecBF[1] = 2.0f * ((q[1] * q[2] - q[0] * q[3]) * vecEF[0] + (0.5f - q[1] * q[1] - q[3] * q[3]) * vecEF[1] + (q[2] * q[3] + q[0] * q[1]) * vecEF[2]);
//
//     vecBF[2] = 2.0f * ((q[1] * q[3] + q[0] * q[2]) * vecEF[0] + (q[2] * q[3] - q[0] * q[1]) * vecEF[1] + (0.5f - q[1] * q[1] - q[2] * q[2]) * vecEF[2]);
// }
//
// const INS_t *get_INS_point(void)
// {
//     return &INS;
// }
//
//
//
//
// /////////////////////////////////////////////////////////////////////////
//
// // ????????芥??
// void MadgwickAHRS_Init(float beta_init, float sampleFreq_init)
// {
//     beta = beta_init;
//     sampleFreq = sampleFreq_init;
//     q0 = 1.0f;
//     q1 = 0.0f;
//     q2 = 0.0f;
//     q3 = 0.0f;
//
//     // ????????″??兼护娉㈠?ㄥ????
//     P_roll = 1.0f;
//     Q_roll = 0.01f;
//     R_roll = 0.1f;
//     angle_estimate_roll = 0.0f;
//     bias_estimate_roll = 0.0f;
//
//     P_pitch = 1.0f;
//     Q_pitch = 0.01f;
//     R_pitch = 0.1f;
//     angle_estimate_pitch = 0.0f;
//     bias_estimate_pitch = 0.0f;
//
//     P_yaw = 1.0f;
//     Q_yaw = 0.01f;
//     R_yaw = 0.1f;
//     angle_estimate_yaw = 0.0f;
//     bias_estimate_yaw = 0.0f;
// }
//
// // ?″??兼护娉㈠??
// static void kalmanFilter(float *roll, float *pitch, float *yaw)
// {
//     // Roll
//     float rate_roll = *roll - bias_estimate_roll;
//     P_roll += Q_roll;
//     float K_roll = P_roll / (P_roll + R_roll);
//     angle_estimate_roll += K_roll * (*roll - angle_estimate_roll);
//     bias_estimate_roll += K_roll * rate_roll;
//     P_roll *= (1.0f - K_roll);
//     *roll = angle_estimate_roll;
//
//     // Pitch
//     float rate_pitch = *pitch - bias_estimate_pitch;
//     P_pitch += Q_pitch;
//     float K_pitch = P_pitch / (P_pitch + R_pitch);
//     angle_estimate_pitch += K_pitch * (*pitch - angle_estimate_pitch);
//     bias_estimate_pitch += K_pitch * rate_pitch;
//     P_pitch *= (1.0f - K_pitch);
//     *pitch = angle_estimate_pitch;
//
//     // Yaw
//     float rate_yaw = *yaw - bias_estimate_yaw;
//     P_yaw += Q_yaw;
//     float K_yaw = P_yaw / (P_yaw + R_yaw);
//     angle_estimate_yaw += K_yaw * (*yaw - angle_estimate_yaw);
//     bias_estimate_yaw += K_yaw * rate_yaw;
//     P_yaw *= (1.0f - K_yaw);
//     *yaw = angle_estimate_yaw;
// }
//
// void MadgwickAHRS_UpdateIMU(float gx, float gy, float gz, float ax, float ay, float az)
// {
//     float recipNorm;
//     float s0, s1, s2, s3;
//     float qDot1, qDot2, qDot3, qDot4;
//     float _2q0 = 2.0f * q0;
//     float _2q1 = 2.0f * q1;
//     float _2q2 = 2.0f * q2;
//     float _2q3 = 2.0f * q3;
//     float _4q0 = 4.0f * q0;
//     float _4q1 = 4.0f * q1;
//     float _4q2 = 4.0f * q2;
//     float _8q1 = 8.0f * q1;
//     float _8q2 = 8.0f * q2;
//     float q0q0 = q0 * q0;
//     float q1q1 = q1 * q1;
//     float q2q2 = q2 * q2;
//     float q3q3 = q3 * q3;
//
//     // 姝ｅ父??????搴?璁℃?????
//     recipNorm = sqrtf(ax * ax + ay * ay + az * az);
//     if (recipNorm == 0.0f)
//     {
//         return;
//     }
//     recipNorm = 1.0f / recipNorm;
//     ax *= recipNorm;
//     ay *= recipNorm;
//     az *= recipNorm;
//
//     // 璁＄??姊?搴?涓???娉????????芥??
//     s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
//     s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
//     s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
//     s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;
//
//     recipNorm = 1.0f / sqrtf(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
//     s0 *= recipNorm;
//     s1 *= recipNorm;
//     s2 *= recipNorm;
//     s3 *= recipNorm;
//
//     // ?存?板??????
//     qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz) - beta * s0;
//     qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy) - beta * s1;
//     qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx) - beta * s2;
//     qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx) - beta * s3;
//
//     q0 += qDot1 * (1.0f / sampleFreq);
//     q1 += qDot2 * (1.0f / sampleFreq);
//     q2 += qDot3 * (1.0f / sampleFreq);
//     q3 += qDot4 * (1.0f / sampleFreq);
//
//     // 姝ｅ父????????
//     recipNorm = 1.0f / sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
//     q0 *= recipNorm;
//     q1 *= recipNorm;
//     q2 *= recipNorm;
//     q3 *= recipNorm;
//
//     // 璁＄??娆ф??瑙?骞跺??ㄥ?″??兼护娉?
//     float roll, pitch, yaw;
//     MadgwickAHRS_GetEulerAngles(&roll, &pitch, &yaw);
//     kalmanFilter(&roll, &pitch, &yaw);
//
//     INS.MPitch = pitch * ANGLE_TO_RADIAN;
//     INS.MRoll = roll * ANGLE_TO_RADIAN;
//     INS.MYaw = yaw * ANGLE_TO_RADIAN;
// }
//
// void MadgwickAHRS_GetQuaternion(float *q0_out, float *q1_out, float *q2_out, float *q3_out)
// {
//     *q0_out = q0;
//     *q1_out = q1;
//     *q2_out = q2;
//     *q3_out = q3;
// }
//
// void MadgwickAHRS_GetEulerAngles(float *roll, float *pitch, float *yaw)
// {
//     *roll = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2)) * RAD_TO_DEG;
//     *pitch = asinf(2.0f * (q0 * q2 - q3 * q1)) * RAD_TO_DEG;
//     *yaw = atan2f(2.0f * (q0 * q3 + q1 * q2), 1.0f - 2.0f * (q2 * q2 + q3 * q3)) * RAD_TO_DEG;
// }

/**
 ******************************************************************************
 * @file    ins_task.c
 * @author  Wang Hongxi
 * @version V2.0.0
 * @date    2022/2/23
 * @brief
 ******************************************************************************
 * @attention
 *
 ******************************************************************************
 */
#include "INS_task.h"
#include "controller.h"
#include "QuaternionEKF.h"
#include "VQF_filter.h"
#include "bsp_PWM.h"

INS_t INS;
IMU_Param_t IMU_Param;
PID_t TempCtrl = {0};

const float xb[3] = {1, 0, 0};
const float yb[3] = {0, 1, 0};
const float zb[3] = {0, 0, 1};

uint32_t INS_DWT_Count = 0;
static float dt = 0, t = 0;
uint8_t ins_debug_mode = 0;
float RefTemp = 40;

static void IMU_Param_Correction(IMU_Param_t *param, float gyro[3], float accel[3]);

void First_order_low_pass_filter(float a,float x,float* y,float* last_y)
{
    *y = a * x + (1 - a) * (*last_y);
    *last_y = *y;
}

void INS_Init(void)
{
    IMU_Param.scale[X] = 1;
    IMU_Param.scale[Y] = 1;
    IMU_Param.scale[Z] = 1;
    IMU_Param.Yaw = 0;
    IMU_Param.Pitch = 0;
    IMU_Param.Roll = 0;
    IMU_Param.flag = 1;

#if INS_USE_VQF
    vqf_init(&vqf_filter, 0.001f);
#else
    IMU_QuaternionEKF_Init(10, 0.001, 10000000, 1, 0);
#endif
    // imu heat init
    // pid_init(&TempCtrl, 2000, 300, 0, 1000, 20, 0, 0, 0, 0, 0, 0, 0);
    // HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1);

    INS.AccelLPF = 0.0085;
}

void INS_task(void)
{
    static uint32_t count = 0;
    const float gravity[3] = {0, 0, 9.7985f};
    dt = DWT_GetDeltaT(&INS_DWT_Count);
    t += dt;

    // ins update
    if ((count % 1) == 0)
    {
        BMI088_Read(&BMI088);

        First_order_low_pass_filter(dt/(dt+ 1/(2*PI*40)),BMI088.Accel[X],&INS.Accel[X],&INS.last_Accel[X]);
        First_order_low_pass_filter(dt/(dt+ 1/(2*PI*40)),BMI088.Accel[Y],&INS.Accel[Y],&INS.last_Accel[Y]);
        First_order_low_pass_filter(dt/(dt+ 1/(2*PI*40)),BMI088.Accel[Z],&INS.Accel[Z],&INS.last_Accel[Z]);
        First_order_low_pass_filter(dt/(dt+ 1/(2*PI*40)),BMI088.Gyro[X],&INS.Gyro[X],&INS.last_Gyro[X]);
        First_order_low_pass_filter(dt/(dt+ 1/(2*PI*40)),BMI088.Gyro[Y],&INS.Gyro[Y],&INS.last_Gyro[Y]);
        First_order_low_pass_filter(dt/(dt+ 1/(2*PI*40)),BMI088.Gyro[Z],&INS.Gyro[Z],&INS.last_Gyro[Z]);

        // INS.Accel[Y] = BMI088.Accel[Y];
        // INS.Accel[Z] = BMI088.Accel[Z];
        // INS.Gyro[X] = BMI088.Gyro[X];
        // INS.Gyro[Y] = BMI088.Gyro[Y];
        // INS.Gyro[Z] = BMI088.Gyro[Z];

        // demo function,用于??正安装?????,??以不??,本demo暂时没用
        // IMU_Param_Correction(&IMU_Param, INS.Gyro, INS.Accel);

        // 计算重力加速度矢量和b系的XY两轴的夹??,??用作功能扩展,本demo暂时没用
        INS.atanxz = -atan2f(INS.Accel[X], INS.Accel[Z]) * 180 / PI;
        INS.atanyz = atan2f(INS.Accel[Y], INS.Accel[Z]) * 180 / PI;

        // 核心函数,EKF更新四元??
#if INS_USE_VQF
        vqf_filter.gyrTs = (dt > 0.0f && dt < 0.05f) ? dt : 0.001f;
        vqf_filter.accTs = vqf_filter.gyrTs;
        vqf_update(&vqf_filter, INS.Gyro[X], INS.Gyro[Y], INS.Gyro[Z], INS.Accel[X], INS.Accel[Y], INS.Accel[Z]);
        vqf_output(&vqf_filter);

        INS.VQF_Yaw = vqf_filter.yaw * ANGLE_TO_RADIAN;
        INS.VQF_Roll = vqf_filter.roll * ANGLE_TO_RADIAN;
        INS.VQF_Pitch = -vqf_filter.pitch * ANGLE_TO_RADIAN;
        INS.VQF_YawTotalAngle = vqf_filter.YawTotalAngle * ANGLE_TO_RADIAN;

        memcpy(INS.q, vqf_filter.q, sizeof(vqf_filter.q));
#else
        IMU_QuaternionEKF_Update(INS.Gyro[X], INS.Gyro[Y], INS.Gyro[Z], INS.Accel[X], INS.Accel[Y], INS.Accel[Z], dt);

        memcpy(INS.q, QEKF_INS.q, sizeof(QEKF_INS.q));
#endif

        // 机体系基向量??换到导航坐标系，??例选取??性系为???航??
        BodyFrameToEarthFrame(xb, INS.xn, INS.q);
        BodyFrameToEarthFrame(yb, INS.yn, INS.q);
        BodyFrameToEarthFrame(zb, INS.zn, INS.q);

        // 将重力从导航坐标系n??换到机体系b,随后根据加速度计数??计算运动加速度
        float gravity_b[3];
        EarthFrameToBodyFrame(gravity, gravity_b, INS.q);
        for (uint8_t i = 0; i < 3; i++) // 同样过一??低通滤??
        {
            INS.MotionAccel_b[i] = (INS.Accel[i] - gravity_b[i]) * dt / (INS.AccelLPF + dt) + INS.MotionAccel_b[i] * INS.AccelLPF / (INS.AccelLPF + dt);
        }
        BodyFrameToEarthFrame(INS.MotionAccel_b, INS.MotionAccel_n, INS.q); // ??换回导航系n

        // 获取最终数值
#if INS_USE_VQF
        INS.Yaw = INS.VQF_Yaw;
        INS.Roll = INS.VQF_Roll;
        INS.Pitch = INS.VQF_Pitch;
        INS.YawTotalAngle = INS.VQF_YawTotalAngle;
#else
        INS.Yaw = QEKF_INS.Yaw * ANGLE_TO_RADIAN;
        INS.Roll = QEKF_INS.Pitch * ANGLE_TO_RADIAN;
        INS.Pitch = -QEKF_INS.Roll * ANGLE_TO_RADIAN;
        INS.YawTotalAngle = QEKF_INS.YawTotalAngle * ANGLE_TO_RADIAN;
#endif
    }

    // temperature control
    if ((count % 2) == 0)
    {
        // 500hz
        // IMU_Temperature_Ctrl();
    }

    if ((count % 1000) == 0)
    {
        // 200hz
    }

    count++;
}


/**
 * @brief          Transform 3dvector from BodyFrame to EarthFrame
 * @param[1]       vector in BodyFrame
 * @param[2]       vector in EarthFrame
 * @param[3]       quaternion
 */
void BodyFrameToEarthFrame(const float *vecBF, float *vecEF, float *q)
{
    vecEF[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * vecBF[0] +
                       (q[1] * q[2] - q[0] * q[3]) * vecBF[1] +
                       (q[1] * q[3] + q[0] * q[2]) * vecBF[2]);

    vecEF[1] = 2.0f * ((q[1] * q[2] + q[0] * q[3]) * vecBF[0] +
                       (0.5f - q[1] * q[1] - q[3] * q[3]) * vecBF[1] +
                       (q[2] * q[3] - q[0] * q[1]) * vecBF[2]);

    vecEF[2] = 2.0f * ((q[1] * q[3] - q[0] * q[2]) * vecBF[0] +
                       (q[2] * q[3] + q[0] * q[1]) * vecBF[1] +
                       (0.5f - q[1] * q[1] - q[2] * q[2]) * vecBF[2]);
}

/**
 * @brief          Transform 3dvector from EarthFrame to BodyFrame
 * @param[1]       vector in EarthFrame
 * @param[2]       vector in BodyFrame
 * @param[3]       quaternion
 */
void EarthFrameToBodyFrame(const float *vecEF, float *vecBF, float *q)
{
    vecBF[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * vecEF[0] +
                       (q[1] * q[2] + q[0] * q[3]) * vecEF[1] +
                       (q[1] * q[3] - q[0] * q[2]) * vecEF[2]);

    vecBF[1] = 2.0f * ((q[1] * q[2] - q[0] * q[3]) * vecEF[0] +
                       (0.5f - q[1] * q[1] - q[3] * q[3]) * vecEF[1] +
                       (q[2] * q[3] + q[0] * q[1]) * vecEF[2]);

    vecBF[2] = 2.0f * ((q[1] * q[3] + q[0] * q[2]) * vecEF[0] +
                       (q[2] * q[3] - q[0] * q[1]) * vecEF[1] +
                       (0.5f - q[1] * q[1] - q[2] * q[2]) * vecEF[2]);
}

/**
 * @brief reserved.用于????IMU安????????与标度因数?????,即陀螺仪轴和云台轴的安???偏??
 *
 *
 * @param param IMU参数
 * @param gyro  角速度
 * @param accel 加速度
 */
static void IMU_Param_Correction(IMU_Param_t *param, float gyro[3], float accel[3])
{
    static float lastYawOffset, lastPitchOffset, lastRollOffset;
    static float c_11, c_12, c_13, c_21, c_22, c_23, c_31, c_32, c_33;
    float cosPitch, cosYaw, cosRoll, sinPitch, sinYaw, sinRoll;

    if (fabsf(param->Yaw - lastYawOffset) > 0.001f ||
        fabsf(param->Pitch - lastPitchOffset) > 0.001f ||
        fabsf(param->Roll - lastRollOffset) > 0.001f || param->flag)
    {
        cosYaw = arm_cos_f32(param->Yaw / 57.295779513f);
        cosPitch = arm_cos_f32(param->Pitch / 57.295779513f);
        cosRoll = arm_cos_f32(param->Roll / 57.295779513f);
        sinYaw = arm_sin_f32(param->Yaw / 57.295779513f);
        sinPitch = arm_sin_f32(param->Pitch / 57.295779513f);
        sinRoll = arm_sin_f32(param->Roll / 57.295779513f);

        // 1.yaw(alpha) 2.pitch(beta) 3.roll(gamma)
        c_11 = cosYaw * cosRoll + sinYaw * sinPitch * sinRoll;
        c_12 = cosPitch * sinYaw;
        c_13 = cosYaw * sinRoll - cosRoll * sinYaw * sinPitch;
        c_21 = cosYaw * sinPitch * sinRoll - cosRoll * sinYaw;
        c_22 = cosYaw * cosPitch;
        c_23 = -sinYaw * sinRoll - cosYaw * cosRoll * sinPitch;
        c_31 = -cosPitch * sinRoll;
        c_32 = sinPitch;
        c_33 = cosPitch * cosRoll;
        param->flag = 0;
    }
    float gyro_temp[3];
    for (uint8_t i = 0; i < 3; i++)
        gyro_temp[i] = gyro[i] * param->scale[i];

    gyro[X] = c_11 * gyro_temp[X] +
              c_12 * gyro_temp[Y] +
              c_13 * gyro_temp[Z];
    gyro[Y] = c_21 * gyro_temp[X] +
              c_22 * gyro_temp[Y] +
              c_23 * gyro_temp[Z];
    gyro[Z] = c_31 * gyro_temp[X] +
              c_32 * gyro_temp[Y] +
              c_33 * gyro_temp[Z];

    float accel_temp[3];
    for (uint8_t i = 0; i < 3; i++)
        accel_temp[i] = accel[i];

    accel[X] = c_11 * accel_temp[X] +
               c_12 * accel_temp[Y] +
               c_13 * accel_temp[Z];
    accel[Y] = c_21 * accel_temp[X] +
               c_22 * accel_temp[Y] +
               c_23 * accel_temp[Z];
    accel[Z] = c_31 * accel_temp[X] +
               c_32 * accel_temp[Y] +
               c_33 * accel_temp[Z];

    lastYawOffset = param->Yaw;
    lastPitchOffset = param->Pitch;
    lastRollOffset = param->Roll;
}

/**
 * @brief 温度控制
 *
 */
// void IMU_Temperature_Ctrl(void)
// {
//     pid_calculate(&TempCtrl, BMI088.Temperature, RefTemp);
//
//     TIM_Set_PWM(&htim10, TIM_CHANNEL_1, fp32_constrain(fp32_rounding(TempCtrl.Output), 0, (fp32)UINT32_MAX));
// }

//------------------------------------functions below are not used in this demo-------------------------------------------------
//----------------------------------you can read them for learning or programming-----------------------------------------------
//----------------------------------they could also be helpful for further design-----------------------------------------------

/**
 * @brief        Update quaternion
 */
void QuaternionUpdate(float *q, float gx, float gy, float gz, float dt)
{
    float qa, qb, qc;

    gx *= 0.5f * dt;
    gy *= 0.5f * dt;
    gz *= 0.5f * dt;
    qa = q[0];
    qb = q[1];
    qc = q[2];
    q[0] += (-qb * gx - qc * gy - q[3] * gz);
    q[1] += (qa * gx + qc * gz - q[3] * gy);
    q[2] += (qa * gy - qb * gz + q[3] * gx);
    q[3] += (qa * gz + qb * gy - qc * gx);
}

/**
 * @brief        Convert quaternion to eular angle
 */
void QuaternionToEularAngle(float *q, float *Yaw, float *Pitch, float *Roll)
{
    *Yaw = atan2f(2.0f * (q[0] * q[3] + q[1] * q[2]), 2.0f * (q[0] * q[0] + q[1] * q[1]) - 1.0f) * 57.295779513f;
    *Pitch = atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]), 2.0f * (q[0] * q[0] + q[3] * q[3]) - 1.0f) * 57.295779513f;
    *Roll = asinf(2.0f * (q[0] * q[2] - q[1] * q[3])) * 57.295779513f;
}

/**
 * @brief        Convert eular angle to quaternion
 */
void EularAngleToQuaternion(float Yaw, float Pitch, float Roll, float *q)
{
    float cosPitch, cosYaw, cosRoll, sinPitch, sinYaw, sinRoll;
    Yaw /= 57.295779513f;
    Pitch /= 57.295779513f;
    Roll /= 57.295779513f;
    cosPitch = arm_cos_f32(Pitch / 2);
    cosYaw = arm_cos_f32(Yaw / 2);
    cosRoll = arm_cos_f32(Roll / 2);
    sinPitch = arm_sin_f32(Pitch / 2);
    sinYaw = arm_sin_f32(Yaw / 2);
    sinRoll = arm_sin_f32(Roll / 2);
    q[0] = cosPitch * cosRoll * cosYaw + sinPitch * sinRoll * sinYaw;
    q[1] = sinPitch * cosRoll * cosYaw - cosPitch * sinRoll * sinYaw;
    q[2] = sinPitch * cosRoll * sinYaw + cosPitch * sinRoll * cosYaw;
    q[3] = cosPitch * cosRoll * sinYaw - sinPitch * sinRoll * cosYaw;
}


const INS_t* get_INS_point(void)
{
    return &INS;
}

