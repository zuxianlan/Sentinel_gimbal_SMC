// /**
//  ******************************************************************************
//  * @file    ins_task.h
//  * @author  Wang Hongxi
//  * @version V2.0.0
//  * @date    2022/2/23
//  * @brief
//  ******************************************************************************
//  * @attention
//  *
//  ******************************************************************************
//  */
// #ifndef __INS_TASK_H
// #define __INS_TASK_H
//
// #include "stdint.h"
// #include "BMI088driver.h"
// #include "QuaternionEKF.h"
// #include "DM_imu.h"
//
// #define X 1
// #define Y 0
// #define Z 2
//
// #define INS_TASK_PERIOD 1
// #define ANGLE_TO_RADIAN ((2 * PI) / 360.0f)
//
// typedef struct
// {
//     float q[4]; // 四元数估计值
//
//     float Gyro[3];  // 角速度
//     float Accel[3]; // 加速度
//     float MotionAccel_b[3]; // 机体坐标加速度
//     float MotionAccel_n[3]; // 绝对系加速度
//
//     float AccelLPF; // 加速度低通滤波系数
//
//     // 加速度在绝对系的向量表示
//     float xn[3];
//     float yn[3];
//     float zn[3];
//
//     float atanxz;
//     float atanyz;
//
//     // 位姿
//     float Roll;
//     float Pitch;
//     float Yaw;
//
// 	//测试位姿
// 	float MPitch;
// 	float MRoll;
// 	float MYaw;
//
//     float YawTotalAngle;
// 	float YawAngleLast;
// 	float YawRoundCount;
//
// 	float v_n;//绝对系沿着水平运动方向的速度
// 	float x_n;//绝对系沿着水平运动方向的位移
//
//     const DM_imu_t *DM_imu;
//
// 	uint8_t ins_flag;
// } INS_t;
//
//
// /**
//  * @brief 用于修正安装误差的参数,demo中可无视
//  *
//  */
// typedef struct
// {
//     uint8_t flag;
//
//     float scale[3];
//
//     float Yaw;
//     float Pitch;
//     float Roll;
// } IMU_Param_t;
//
// extern void INS_Init(void);
// extern void INS_task(void);
//
// void BodyFrameToEarthFrame(const float *vecBF, float *vecEF, float *q);
// void EarthFrameToBodyFrame(const float *vecEF, float *vecBF, float *q);
//
//
// ////////////////////////////////////////////////////////////////////////////////
// void MadgwickAHRS_Init(float beta, float sampleFreq);
// void MadgwickAHRS_UpdateIMU(float gx, float gy, float gz, float ax, float ay, float az);
// void MadgwickAHRS_GetQuaternion(float *q0, float *q1, float *q2, float *q3);
// void MadgwickAHRS_GetEulerAngles(float *roll, float *pitch, float *yaw);
//
//
// const INS_t* get_INS_point(void);
//
// #endif
//


/**
 ******************************************************************************
 * @file    ins_task.h
 * @author  Wang Hongxi
 * @version V2.0.0
 * @date    2022/2/23
 * @brief
 ******************************************************************************
 * @attention
 *
 ******************************************************************************
 */
#ifndef __INS_TASK_H
#define __INS_TASK_H

#include "stdint.h"
#include "BMI088driver.h"
#include "QuaternionEKF.h"

//弧度制转角度制
#define ANGLE_TO_RADIAN ((2 * PI) / 360.0f)


#define X 0
#define Y 1
#define Z 2

#define INS_TASK_PERIOD 1

// Attitude algorithm switch: 0 = EKF, 1 = VQF
#define INS_USE_VQF 1

typedef struct
{
    float q[4]; // 四元数估计值

    float Gyro[3];  // 角速度
    float Accel[3]; // 加速度
    float last_Accel[3];
    float last_Gyro[3];
    float MotionAccel_b[3]; // 机体坐标加速度
    float MotionAccel_n[3]; // 绝对系加速度

    float AccelLPF; // 加速度低通滤波系数

    // 加速度在绝对系的向量表示
    float xn[3];
    float yn[3];
    float zn[3];

    float atanxz;
    float atanyz;

    // 位姿
    float Roll;
    float Pitch;
    float Yaw;
    float YawTotalAngle;

    float VQF_Roll;
    float VQF_Pitch;
    float VQF_Yaw;
    float VQF_YawTotalAngle;
} INS_t;


/**
 * @brief 用于修正安装误差的参数,demo中可无视
 *
 */
typedef struct
{
    uint8_t flag;

    float scale[3];

    float Yaw;
    float Pitch;
    float Roll;
} IMU_Param_t;

extern INS_t INS;

void INS_Init(void);
void INS_task(void);
void IMU_Temperature_Ctrl(void);

void QuaternionUpdate(float *q, float gx, float gy, float gz, float dt);
void QuaternionToEularAngle(float *q, float *Yaw, float *Pitch, float *Roll);
void EularAngleToQuaternion(float Yaw, float Pitch, float Roll, float *q);
void BodyFrameToEarthFrame(const float *vecBF, float *vecEF, float *q);
void EarthFrameToBodyFrame(const float *vecEF, float *vecBF, float *q);

//获取imu姿态指针
const INS_t* get_INS_point(void);

#endif
