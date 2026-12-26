/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       gimbal_task.c/h
  * @brief      
  *             完成云台控制任务，由于云台使用陀螺仪解算出的角度，其范围在（-pi,pi）
  *             故而设置目标角度均为范围，存在许多对角度计算的函数。云台主要分为2种
  *             状态，陀螺仪控制状态是利用板载陀螺仪解算的姿态角进行控制，编码器控制
  *             状态是通过电机反馈的编码值控制的校准，此外还有校准状态，停止状态等。
  * @note       
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. done
  *  V1.1.0     Nov-11-2019     RM              1. add some annotation
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */

#ifndef GIMBAL_TASK_H
#define GIMBAL_TASK_H

#include "struct_typedef.h"
#include "CAN_receive.h"
#include "PID_control.h"
#include "remote_control.h"
#include "user_lib.h"
#include "INS_task.h"
#include "motor_dm.h"
#include "motor_dji.h"
#include "vision_task.h"
#include "Mathh.h"
#include "DM_imu.h"
#include "CAN_comm.h"
#include "fsm.h"
#include "smc.h"

/* ================= Pitch 超螺旋滑模（SUPERTWISTING）参数 =================
 * 与 infantry_gimbal_27 保持一致（同一套 J/c/K/k1/k2/u_max）。
 * 区别：infantry 的 pitch 是 GM6020 电流环，SMC 输出力矩后还要 /Kt 转电流；
 *       本车 pitch 是 DM J4310，MIT 模式直接输出力矩（Control_Torque，单位 N·m），
 *       所以 u_max 就是力矩限幅（4310 初始化时 Torque_Max=10 N·m，这里照 infantry 取 2.3）。
 *   J       等效转动惯量（已把 Kt 并入）
 *   c       线性滑模面系数，s = c*e + e_dot
 *   K       线性趋近增益
 *   k1      超螺旋第一增益（|s|^(1/2) 项）
 *   k2      超螺旋第二增益（积分项，v_dot = -k2*G(s)）
 *   u_max   输出力矩限幅，N·m
 *   pos_eps 位置误差死区，0 = 一直积分
 *   a       sigmoid 切换函数斜率，s 的单位是 rad/s+987
 * 改参数只改这里；gimbal_init() 用这些宏初始化 pitch_smc。 */
#define PITCH_SMC_J                 0.00828f   /* 实测 Pitch 转动惯量 (g_pitch_id.j_kg_m2, 原 0.009f) */
#define PITCH_SMC_C                 22.0f
#define PITCH_SMC_K                 90.0f
#define PITCH_SMC_K1                10.0f
#define PITCH_SMC_K2                1000.0f
#define PITCH_SMC_U_MAX             10.0f
#define PITCH_SMC_POS_EPS           0.0f
#define PITCH_SMC_SIGMOID_A         40.0f

/* RC.sw[2] 触发 pitch 往复阶跃时，离上下硬限位保留的软限位余量。
 * 限位见 gimbal_init()：max_absolute_angle = 0.35f、min_absolute_angle = -0.45f，
 * 行程 = 0.35 - (-0.45) = 0.80 rad，余量 = 5% * 0.80 = 0.04 rad ≈ 2.3°，
 * 软限位 = [-0.41, +0.31]，硬限位仍是 gimbal_init() 里的 [-0.45, +0.35]。
 * 行程改了余量会自动按比例跟着变。 */
#define PITCH_SWEEP_MARGIN_RATIO    (0.05f)

/* 往返换向判据：实际 Pitch 进到软限位 ±该容差以内，才认为"头到位"，下一次拨动才换向（rad）。
 * 不能按目标角换向：目标一步 π/6 会先顶到限位，而头还在中间，就会"在中间掉头"。 */
#define PITCH_SWEEP_ARRIVE_TOL      (0.05f)

/* RC.sw[2] pitch 阶跃测试开关：每跳变一次，pitch 目标角在软限位内往返走 π/6。
 * 改默认值改这里；调试时也可以在线修改变量本身。 */
#define PITCH_STEP_TEST_DEFAULT     false

//pitch speed close-loop PID params, max out and max iout
//pitch 速度环 PID参数以及 PID最大输出，积分输出
#define PITCH_SPEED_PID_KP         2000.0f
#define PITCH_SPEED_PID_KI         1.0f
#define PITCH_SPEED_PID_KD         10.0f
#define PITCH_SPEED_PID_MAX_OUT    30000.0f
#define PITCH_SPEED_PID_MAX_IOUT   10000.0f

//yaw speed close-loop PID params, max out and max iout
//yaw 速度环 PID参数以及 PID最大输出，积分输出
#define YAW_SPEED_PID_KP        3600.0f
#define YAW_SPEED_PID_KI        20.0f
#define YAW_SPEED_PID_KD        0.0f
#define YAW_SPEED_PID_MAX_OUT   30000.0f
#define YAW_SPEED_PID_MAX_IOUT  5000.0f

//pitch gyro angle close-loop PID params, max out and max iout
//pitch 角度环 角度由陀螺仪解算 PID参数以及 PID最大输出，积分输出
#define PITCH_GYRO_ABSOLUTE_PID_KP 15.0f
#define PITCH_GYRO_ABSOLUTE_PID_KI 0.0f
#define PITCH_GYRO_ABSOLUTE_PID_KD 0.0f

#define PITCH_GYRO_ABSOLUTE_PID_MAX_OUT 10.0f
#define PITCH_GYRO_ABSOLUTE_PID_MAX_IOUT 0.0f

//yaw gyro angle close-loop PID params, max out and max iout
//yaw 角度环 角度由陀螺仪解算 PID参数以及 PID最大输出，积分输出
#define YAW_GYRO_ABSOLUTE_PID_KP        26.0f
#define YAW_GYRO_ABSOLUTE_PID_KI        0.0f
#define YAW_GYRO_ABSOLUTE_PID_KD        0.3f
#define YAW_GYRO_ABSOLUTE_PID_MAX_OUT   10.0f
#define YAW_GYRO_ABSOLUTE_PID_MAX_IOUT  0.0f

//pitch encode angle close-loop PID params, max out and max iout
//pitch 角度环 角度由编码器 PID参数以及 PID最大输出，积分输出
#define PITCH_ENCODE_RELATIVE_PID_KP 80.0f
#define PITCH_ENCODE_RELATIVE_PID_KI 1.00f
#define PITCH_ENCODE_RELATIVE_PID_KD 5.0f

#define PITCH_ENCODE_RELATIVE_PID_MAX_OUT 10.0f
#define PITCH_ENCODE_RELATIVE_PID_MAX_IOUT 0.0f

//yaw encode angle close-loop PID params, max out and max iout
//yaw 角度环 角度由编码器 PID参数以及 PID最大输出，积分输出
#define YAW_ENCODE_RELATIVE_PID_KP        8.0f
#define YAW_ENCODE_RELATIVE_PID_KI        0.0f
#define YAW_ENCODE_RELATIVE_PID_KD        0.0f
#define YAW_ENCODE_RELATIVE_PID_MAX_OUT   10.0f
#define YAW_ENCODE_RELATIVE_PID_MAX_IOUT  0.0f

//yaw轴自瞄增量PID
#define YAW_INCREMENT_ERROR_PID_KP                    0.6545f
#define YAW_INCREMENT_ERROR_PID_KI                    0.02f
#define YAW_INCREMENT_ERROR_PID_KD                      0.15f
#define YAW_INCREMENT_ERROR_PID_KF                      0.0f
#define YAW_INCREMENT_ERROR_PID_MAX_IOUT              0.5f
#define YAW_INCREMENT_ERROR_PID_MAX_OUT              0.5f
#define YAW_INCREMENT_ERROR_PID__DEAD_ZONE              0.0f
#define YAW_INCREMENT_ERROR_I_Variable_Speed_A        0.0f
#define YAW_INCREMENT_ERROR_I_Variable_Speed_B        0.0f
#define YAW_INCREMENT_ERROR_I_Separate_Threshold    0.0f

//pitch轴自瞄增量PID
#define PITCH_INCREMENT_ERROR_PID_KP                        0.80f
#define PITCH_INCREMENT_ERROR_PID_KI                        0.01f
#define PITCH_INCREMENT_ERROR_PID_KD                        0.0f
#define PITCH_INCREMENT_ERROR_PID_KF                        0.0f
#define PITCH_INCREMENT_ERROR_PID_MAX_IOUT                1.0f
#define PITCH_INCREMENT_ERROR_PID_MAX_OUT                1.0f
#define PITCH_INCREMENT_ERROR_PID__DEAD_ZONE                0.0f
#define PITCH_INCREMENT_ERROR_I_Variable_Speed_A          0.0f
#define PITCH_INCREMENT_ERROR_I_Variable_Speed_B          0.0f
#define PITCH_INCREMENT_ERROR_I_Separate_Threshold        0.0f

//yaw轴绝对角控制PID
#define YAW_ABSLOUTE_ANGLE_PID_KP                       0.001f
#define YAW_ABSLOUTE_ANGLE_PID_KI                       0.01f
#define YAW_ABSLOUTE_ANGLE_PID_KD                       0.0f
#define YAW_ABSLOUTE_ANGLE_PID_KF                       0.0f
#define YAW_ABSLOUTE_ANGLE_PID_MAX_IOUT                 3.0f
#define YAW_ABSLOUTE_ANGLE_PID_MAX_OUT                  0.5f
#define YAW_ABSLOUTE_ANGLE_PID_DEAD_ZONE                0.0f
#define YAW_ABSLOUTE_ANGLE_I_Variable_Speed_A           0.0f
#define YAW_ABSLOUTE_ANGLE_I_Variable_Speed_B           0.0f
#define YAW_ABSLOUTE_ANGLE_I_Separate_Threshold         0.0f

//pitch轴绝对角度控制PID
#define PITCH_ABSLOUTE_ANGLE_PID_KP                     0.0f//0.35f
#define PITCH_ABSLOUTE_ANGLE_PID_KI                     0.0f//50.0f
#define PITCH_ABSLOUTE_ANGLE_PID_KD                     0.0f//0.08f
#define PITCH_ABSLOUTE_ANGLE_PID_KF                     0.0f
#define PITCH_ABSLOUTE_ANGLE_PID_MAX_IOUT               0.5f
#define PITCH_ABSLOUTE_ANGLE_PID_MAX_OUT                1.0f
#define PITCH_ABSLOUTE_ANGLE_PID_DEAD_ZONE              0.0f
#define PITCH_ABSLOUTE_ANGLE_I_Variable_Speed_A         0.0f
#define PITCH_ABSLOUTE_ANGLE_I_Variable_Speed_B         0.0f
#define PITCH_ABSLOUTE_ANGLE_I_Separate_Threshold       0.0f

//Pitch轴PID角度环PID
#define Pitch_ANGLE_PID_KP                      19.0f//24.0f//17.0f//25.0f
#define Pitch_ANGLE_PID_KI                      1.0f//1.2f
#define Pitch_ANGLE_PID_KD                      0.0f
#define Pitch_ANGLE_PID_KF                      0.0f
#define Pitch_ANGLE_PID_MAX_IOUT           	    (0.5 * PI)
#define Pitch_ANGLE_PID_MAX_OUT             	(1 * PI)
#define Pitch_ANGLE_PID_DEAD_ZONE           	0.0f
#define Pitch_ANGLE_I_Variable_Speed_A          (PI / 8.0f)
#define Pitch_ANGLE_I_Variable_Speed_B          0.001f
// #define Pitch_ANGLE_I_Variable_Speed_A          0.0f
// #define Pitch_ANGLE_I_Variable_Speed_B          0.0f
#define Pitch_ANGLE_I_Separate_Threshold        0.0f

//Pitch轴PID角速度环PID
#define Pitch_Speed_PID_KP                      1.1f//1.4f//1.0f//1.5f//1.0f
#define Pitch_Speed_PID_KI                      0.0f
#define Pitch_Speed_PID_KD                      0.0025f//0.003f//0.0025f
#define Pitch_Speed_PID_KF                      0.0f
#define Pitch_Speed_PID_MAX_IOUT           	    0.5f
#define Pitch_Speed_PID_MAX_OUT             	9.0f
#define Pitch_Speed_PID_DEAD_ZONE           	0.0f
#define Pitch_Speed_I_Variable_Speed_A          0.0f
#define Pitch_Speed_I_Variable_Speed_B          0.0f
#define Pitch_Speed_I_Separate_Threshold        0.0f

//yawGM6020电机角度PID
#define Motor_Steer_Angle_PID_KP 25.0f//25.0f
#define Motor_Steer_Angle_PID_KI 0.8f
#define Motor_Steer_Angle_PID_KD 0.0f
#define Motor_Steer_Angle_PID_KF 0.0f
#define Motor_Steer_Angle_PID_MAX_IOUT (6.0f*PI)//(3.0f*PI)
#define Motor_Steer_Angle_PID_MAX_OUT  (6.0f*PI)//(3.0f*PI)
#define Motor_Steer_Angle_PID_DEAD_ZONE 0.0f
#define Motor_Steer_Angle_I_Variable_Speed_A 0.0f
#define Motor_Steer_Angle_I_Variable_Speed_B 0.0f
#define Motor_Steer_Angle_I_Separate_Threshold 0.0f
//yawGM6020电机角速度PID
#define Motor_Steer_Omega_PID_KP 2.22f//0.08f
#define Motor_Steer_Omega_PID_KI 1.0f//2.0f
#define Motor_Steer_Omega_PID_KD 0.0f
#define Motor_Steer_Omega_PID_KF 0.0f
#define Motor_Steer_Omega_PID_MAX_IOUT 3.0f//1.0f
#define Motor_Steer_Omega_PID_MAX_OUT  3.0f//6.0f
#define Motor_Steer_Omega_PID_DEAD_ZONE 0.01f
#define Motor_Steer_Omega_I_Variable_Speed_A 0.0f
#define Motor_Steer_Omega_I_Variable_Speed_B 0.0f
#define Motor_Steer_Omega_I_Separate_Threshold 0.0f

//小yaw轴PID角度环PID
#define First_YAW_RELATIVE_ANGLE_PID_KP                      30.0f//22.0f//20
#define First_YAW_RELATIVE_ANGLE_PID_KI                      0.2f
#define First_YAW_RELATIVE_ANGLE_PID_KD                      0.00f
#define First_YAW_RELATIVE_ANGLE_PID_KF                      0.0f
#define First_YAW_RELATIVE_ANGLE_PID_MAX_IOUT           	 (4 * PI)
#define First_YAW_RELATIVE_ANGLE_PID_MAX_OUT             	 (4 * PI)
#define First_YAW_RELATIVE_ANGLE_PID_DEAD_ZONE           	 0.0f
#define First_YAW_RELATIVE_ANGLE_I_Variable_Speed_A          (PI / 4.0f)
#define First_YAW_RELATIVE_ANGLE_I_Variable_Speed_B          0.0001f
#define First_YAW_RELATIVE_ANGLE_I_Separate_Threshold        0.0f

//小yaw轴PID角速度环PID
#define First_YAW_RELATIVE_Speed_PID_KP                      1.5f
#define First_YAW_RELATIVE_Speed_PID_KI                      0.0f
#define First_YAW_RELATIVE_Speed_PID_KD                      0.00f
#define First_YAW_RELATIVE_Speed_PID_KF                      0.0f
#define First_YAW_RELATIVE_Speed_PID_MAX_IOUT           	 20.0f
#define First_YAW_RELATIVE_Speed_PID_MAX_OUT             	 9.0f
#define First_YAW_RELATIVE_Speed_PID_DEAD_ZONE           	 0.0f
#define First_YAW_RELATIVE_Speed_I_Variable_Speed_A          3.0f
#define First_YAW_RELATIVE_Speed_I_Variable_Speed_B          0.1f
#define First_YAW_RELATIVE_Speed_I_Separate_Threshold        0.0f

//小yaw轴PID角度环PID
#define Second_YAW_ANGLE_PID_KP                      18.0f
#define Second_YAW_ANGLE_PID_KI                      0.5f
#define Second_YAW_ANGLE_PID_KD                      0.01f
#define Second_YAW_ANGLE_PID_KF                      0.0f
#define Second_YAW_ANGLE_PID_MAX_IOUT           	 (4 * PI)
#define Second_YAW_ANGLE_PID_MAX_OUT             	 (4 * PI)
#define Second_YAW_ANGLE_PID_DEAD_ZONE           	 0.0f
#define Second_YAW_ANGLE_I_Variable_Speed_A          (PI / 4.0f)
#define Second_YAW_ANGLE_I_Variable_Speed_B          0.0001f
#define Second_YAW_ANGLE_I_Separate_Threshold        0.0f

//小yaw轴PID角速度环PID
#define Second_YAW_Speed_PID_KP                      1.2f
#define Second_YAW_Speed_PID_KI                      0.03f
#define Second_YAW_Speed_PID_KD                      0.0001f
#define Second_YAW_Speed_PID_KF                      0.0f
#define Second_YAW_Speed_PID_MAX_IOUT           	 20.0f
#define Second_YAW_Speed_PID_MAX_OUT             	 10.0f
#define Second_YAW_Speed_PID_DEAD_ZONE           	 0.0f
#define Second_YAW_Speed_I_Variable_Speed_A          3.0f
#define Second_YAW_Speed_I_Variable_Speed_B          0.1f
#define Second_YAW_Speed_I_Separate_Threshold        0.0f


//任务初始化 空闲一段时间
#define GIMBAL_TASK_INIT_TIME 400
//yaw,pitch控制通道以及状态开关通道
#define YAW_CHANNEL   2
#define PITCH_CHANNEL 3
#define GIMBAL_MODE_CHANNEL 1
//turn 180°
//掉头180 按键
#define TURN_KEYBOARD KEY_PRESSED_OFFSET_F
//turn speed
//掉头云台速度
#define TURN_SPEED    0.04f
//测试按键尚未使用
#define TEST_KEYBOARD KEY_PRESSED_OFFSET_R
//rocker value deadband
//遥控器输入死区，因为遥控器存在差异，摇杆在中间，其值不一定为零
#define RC_DEADBAND   25 //15
#define DR16_Rocker_Dead_Zone 0.1f


#define YAW_RC_SEN    -0.000005f
#define PITCH_RC_SEN  -0.000004f //0.0050.000005f

// DR16摇杆对云台yaw灵敏度系数(0.002 * PI表示yaw速度最大时为1rpm)
#define DR16_Rocker_Yaw_Resolution (0.0005f * PI)
#define DR16_Rocker_Pitch_Resolution (0.0010f * PI)

#define YAW_MOUSE_SEN   0.00005f
#define PITCH_MOUSE_SEN 0.00015f

#define YAW_ENCODE_SEN    0.01f
#define PITCH_ENCODE_SEN  0.01f

#define GIMBAL_CONTROL_TIME 1

#define PITCH_TURN  1
#define YAW_TURN    0

//电机码盘值最大以及中值
#define HALF_ECD_RANGE  4096
#define ECD_RANGE       8191
//云台初始化回中值，允许的误差,并且在误差范围内停止一段时间以及最大时间6s后解除初始化状态，
#define GIMBAL_INIT_ANGLE_ERROR     0.01f
#define GIMBAL_INIT_STOP_TIME       100
#define GIMBAL_INIT_TIME            1000
#define GIMBAL_CALI_REDUNDANT_ANGLE 0.1f
//云台初始化回中值的速度以及控制到的角度
#define GIMBAL_INIT_PITCH_SPEED     0.003f
#define GIMBAL_INIT_YAW_SPEED       0.005f

#define INIT_YAW_SET    0.0f
#define INIT_PITCH_SET  0.0f

//云台校准中值的时候，发送原始电流值，以及堵转时间，通过陀螺仪判断堵转
#define GIMBAL_CALI_MOTOR_SET   8000
#define GIMBAL_CALI_STEP_TIME   2000
#define GIMBAL_CALI_GYRO_LIMIT  0.1f

#define GIMBAL_CALI_PITCH_MAX_STEP  1
#define GIMBAL_CALI_PITCH_MIN_STEP  2
#define GIMBAL_CALI_YAW_MAX_STEP    3
#define GIMBAL_CALI_YAW_MIN_STEP    4

#define GIMBAL_CALI_START_STEP  GIMBAL_CALI_PITCH_MAX_STEP
#define GIMBAL_CALI_END_STEP    5

//判断遥控器无输入的时间以及遥控器无输入判断，设置云台yaw回中值以防陀螺仪漂移
#define GIMBAL_MOTIONLESS_RC_DEADLINE 10
#define GIMBAL_MOTIONLESS_TIME_MAX    3000

//电机编码值转化成角度值
#ifndef MOTOR_ECD_TO_RAD
#define MOTOR_ECD_TO_RAD 0.000766990394f //      2*  PI  /8192
#endif

//低通滤波系数
#define GIMBAL_YAW_AUTO_SCAN_NUM 133.3f
#define GIMBAL_PITCH_AUTO_SCAN_NUM 133.3f

//云台pitch轴最大值相对角度  0x004D
#define GIMBAL_PITCH_MAX_ENCODE  500//0x1860
//云台pitch轴最小相对角
#define GIMBAL_PITCH_MIN_ENCODE 1700
//云台pitch轴中值
#define GIMBAL_PITCH_OFFSET_ENCODE 1200//0x1A09
//云台yaw轴中值
#define GIMBAL_YAW_OFFSET_ENCODE 0x1C07
//yaw轴后侧中值
#define GIMBAL_YAW_LAST_OFFSET_ENCODE (((GIMBAL_YAW_OFFSET_ENCODE + HALF_ECD_RANGE) > ECD_RANGE) ? (GIMBAL_YAW_OFFSET_ENCODE + HALF_ECD_RANGE - ECD_RANGE) : (GIMBAL_YAW_OFFSET_ENCODE + HALF_ECD_RANGE))
//云台yaw轴陀螺仪误差

#define INS_YAW_ERROR 0


//云台初始化计数最大值
#define INIT_STOP_COUNT  200
//云台摇摆yaw轴摇摆运动限幅,该数据为yaw轴中值到两边极限的角度范围,该角为绝对角
#define GIMBAL_YAW_SWING_RANGE (PI / 2)
//云台pitch轴摇摆运动向下最大编码值
#define GIMBAL_PITCH_SWING_DOWN_ECD GIMBAL_PITCH_MAX_ENCODE
//云台pitch轴摇摆运动向上最大编码值
#define GIMBAL_PITCH_SWING_UO_ECD GIMBAL_PITCH_MIN_ENCODE
//云台yaw轴运动步长(单位为rad)
#define GIMBAL_YAW_SWING_STE 0.01f;
//云台pitch轴运动步长(单位为rad)
#define GIMBAL_PITCH_SWING_STEP 0.01f
//云台yaw轴pitch轴设置最大时间
#define GIMBAL_SWING_STOP_COUNT 1000

//yaw轴扫描范围，以中心为基础 半个范围
#define YAW_SCAN_RANGE  0.68f
//pitch轴扫描范围，以中心值为基础
#define PITCH_SCAN_RANGE 0.4f

//pitch轴中心
#define PITCH_CENTER_VAL -0.05f

//yaw轴扫描步长 rad/S
#define YAW_SCAN_SPEED 0.8f
//pitch轴扫描步长 rad/s
#define PITCH_SCAN_SPEED 0.65f//0.85f//1.05f
//yaw轴扫描速度
#define YAW_SCAN_SPD  2.0f

//yaw轴扫描周期
#define YAW_SCAN_FREQUENCY (2 * YAW_SCAN_RANGE / YAW_SCAN_SPEED)
//pitch轴扫描周期
#define PITCH_SCAN_FREQUENCY (2 * PITCH_SCAN_RANGE / PITCH_SCAN_SPEED)


//线性控制器前馈系数
#define YAW_FEED_FORWARD 0.9f
#define PITCH_FEED_FORWARD 0.95f

//角度误差项系数
#define K_YAW_ANGLE_ERROR 100000.0f//186000.0f
#define K_PITCH_ANGLE_ERROR 402000.0f//182000.0f


//速度项系数
#define K_YAW_ANGLE_SPEED 5000.0f//24000.0f
#define K_PITCH_ANGLE_SPEED 10000.0f//9600.0f
//最大最小输出
#define YAW_MAX_OUT 32000.0f
#define YAW_MIX_OUT -32000.0f
#define PITCH_MAX_OUT 30000.0f
#define PITCH_MIX_OUT -30000.0f

typedef enum
{
    GIMBAL_MOTOR_RAW = 0, //电机原始值控制
    GIMBAL_MOTOR_GYRO,    //电机陀螺仪角度控制
    GIMBAL_MOTOR_ENCONDE, //电机编码值角度控制
    GIMBAL_MOTOR_INIT,
}gimbal_motor_mode_e;

//哨兵扫描结构体，用于在上位机未识别到目标时自动扫描做准备
typedef struct
{
    // 扫描低通滤波结构体
    first_order_filter_type_t pitch_auto_scan_first_order_filter;
    first_order_filter_type_t yaw_auto_scan_first_order_filter;

    //yaw轴中心值
    fp32 yaw_center_value;
    //pitch轴中心值
    fp32 pitch_center_value;

    //yaw轴运动幅度
    fp32 yaw_range;
    //pitch轴运动幅度
    fp32 pitch_range;

    //当前运行时间 单位s
    fp32 scan_run_time;
    //初始计时时间 单位s
    fp32 scan_begin_time;
    fp32 scan_transit_time;

    //yaw轴扫描周期 单位s
    fp32 scan_yaw_frequency;
    //pitch轴扫描周期  单位s
    fp32 scan_pitch_frequency;

}scan_t;


//云台电机二阶线性控制器
typedef struct
{
    //设定值
    fp32 set_angle;
    //当前角度   一阶状态
    fp32 cur_angle;
    //当前角速度 二阶状态
    fp32 cur_angle_speed;
    //角度误差项 一阶状态误差
    fp32 angle_error;
    //前馈项，用于消除系统固有扰动
    fp32 feed_forward;
    //输出值
    fp32 output;
    //最大输出值
    fp32 max_out;
    //最小输出值
    fp32 min_out;

    //前馈项系数
    fp32 k_feed_forward;
    //误差项系数
    fp32 k_angle_error;
    //二阶角速度项系数
    fp32 k_angle_speed;

}gimbal_motor_second_order_linear_controller_t;

typedef struct
{
    Motor_DM_Normal dm_gimbal_motor;
    Motor_DM_1_To_4 dm_gimbal_1_To_4motor;
    Motor_GM6020 GM6020;

    //二阶线性控制器
    gimbal_motor_second_order_linear_controller_t gimbal_motor_second_order_linear_controller;
    //PID控制器
    PID_control Absloute_Angle_PID;
    PID_control abs_PID;

    //PID控制器
    PID_control PID_Angle;
    PID_control PID_Omega;

    PID_control PID_Relative_Angle;
    PID_control PID_Relative_Omega;

    gimbal_motor_mode_e gimbal_motor_mode;
    gimbal_motor_mode_e last_gimbal_motor_mode;
    uint16_t offset_ecd;
    fp32 max_relative_angle; //rad
    fp32 min_relative_angle; //rad
    fp32 min_absolute_angle; //rad
    fp32 max_absolute_angle; //rad

    fp32 relative_angle;     //rad
    fp32 relative_angle_set; //rad
    fp32 absolute_angle;     //rad
    fp32 absolute_angle_set; //rad

    fp32 motor_gyro;         //rad/s
    fp32 motor_gyro_set;
    fp32 raw_cmd_current;
    fp32 current_set;
    int16_t given_current;
    int frist_ecd;
    int zero_ecd_flag;
    int last_zero_ecd;


    //ESO观测器
    fp32 theta_prediction;
    fp32 omega_prediction;
    fp32 disturbance_prediction;
    fp32 theta_prediction_last;
    fp32 omega_prediction_last;
    fp32 disturbance_prediction_last;
    fp32 w0;
    fp32 I;
    fp32 dt;
}gimbal_motor_t;

// 哨兵云台电机运动命令,经滤波处理后的数值
// typedef struct
// {
//     // 本次云台yaw轴数值
//     fp32 gimbal_yaw;
//     // 本次云台pitch轴数值
//     fp32 gimbal_pitch;
//     //云台模式
//     //robot_mode_e robot_mode;
// } gimbal_vision_control_t;

typedef struct
{
    //远程遥控器指针
    const RC_ctrl_t *gimbal_rc_ctrl;

    //获取视觉上位机数据
    const gimbal_vision_control_t *gimbal_vision_point;
    const uint8_t *vision_target_follow_state;
    // VT13遥控器指针
    const VT13_RC_True_t *gimbal_vt13_ctrl;

    //自动扫描结构体
    scan_t gimbal_auto_scan;

    //IMU结构体指针
    const INS_t *gimbal_INS_point;

    //场地yaw轴正方向
    fp32 yaw_positive_direction;

    gimbal_motor_t gimbal_second_yaw_GM6020;
    gimbal_motor_t gimbal_pitch_j4310;

    PID_control YAW_Increment_Error;
    PID_control PITCH_Increment_Error;

    bool auto_mod;

    float err;
    uint8_t Obstacle_Avoidance_flag;
    uint8_t last_flag;

    float first_pos;
    FSM_t FSM;
    FSM_t FSM_Pitch;

    bool_t auto_flag;

    int16_t small_big_raletive_angle;

}gimbal_control_t;

typedef enum
{
    Normal,
    Suspect,
    Confirm,
    Progress,
}Avoid_Status;


/**
  * @brief          返回yaw 电机数据指针
  * @param[in]      none
  * @retval         yaw电机指针
  */
extern const gimbal_motor_t *get_yaw_motor_point(void);

/**
  * @brief          返回pitch 电机数据指针
  * @param[in]      none
  * @retval         pitch
  */
extern const gimbal_motor_t *get_pitch_motor_point(void);

/**
  * @brief          云台任务，间隔 GIMBAL_CONTROL_TIME 1ms
  * @param[in]      pvParameters: 空
  * @retval         none
  */

//获取场地正方向
fp32 get_yaw_positive_direction(void);

void smooth_transition(float *current_value, float target_value, float smoothing_factor);

static void gimbal_output_to_motor(gimbal_control_t *gimbal);

//云台任务结构体
extern gimbal_control_t gimbal_control;
extern SMC_Pitch_t smc;

/* RC.sw[2] pitch 阶跃测试开关，定义在 gimbal_task.c */
extern bool pitch_step_test_enable;

#endif
