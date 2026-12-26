/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       gimbal_task.c/h
  * @brief      gimbal control task, because use the euler angle calculated by
  *             gyro sensor, range (-pi,pi), angle set-point must be in this
  *             range.gimbal has two control mode, gyro mode and enconde mode
  *             gyro mode: use euler angle to control, encond mode: use enconde
  *             angle to control. and has some special mode:cali mode, motionless
  *             mode.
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

#include "gimbal_task.h"
#include "main.h"
#include "cmsis_os.h"
#include "arm_math.h"
#include "CAN_receive.h"
#include "user_lib.h"
#include "remote_control.h"
#include "gimbal_behaviour.h"
#include "PID_control.h"
#include "chassis_task.h"
#include "vofa.h"
//#include "shoot_task.h"
#include "Sliding.h"
#include "smc.h"

#ifndef GIMBAL_YAW_PRBS_ISID_ENABLE
#define GIMBAL_YAW_PRBS_ISID_ENABLE 0
#endif

#ifndef GIMBAL_PITCH_PRBS_ISID_ENABLE
#define GIMBAL_PITCH_PRBS_ISID_ENABLE 0
#endif

#if GIMBAL_YAW_PRBS_ISID_ENABLE || GIMBAL_PITCH_PRBS_ISID_ENABLE
#include "prbs_isid.h"
#define GIMBAL_RAD_TO_DEG_F (180.0f / PI)
#endif

#if GIMBAL_YAW_PRBS_ISID_ENABLE
PrbsIsid g_yaw_id;
#endif

#if GIMBAL_PITCH_PRBS_ISID_ENABLE
PrbsIsid g_pitch_id;
#endif

/* 云台纯 LQR+I 固化参数（Pitch 含重力补偿，无 LESO） */
static const fp32 g_yaw_k1         = 48.0f;    /* 在线自瞄寻优固化 (Test 6) */
static const fp32 g_yaw_k2         = 2.75f;    /* 阻尼增益 A/(rad/s) */
static const fp32 g_yaw_ff_scale   = 0.85f;    /* 自瞄速度前馈缩放 */
static const fp32 g_yaw_ki         = 3.0f;     /* 小积分增益 A/(rad·s)，抑制直流偏置 */
static const fp32 g_yaw_i_max      = 0.25f;    /* 积分限幅 A */
static fp32 g_yaw_integral         = 0.0f;

/* Pitch: LQR(PD) + 积分(组成PID) + 带角度重力补偿（不加 LESO） */
static const fp32 g_pitch_k1       = 30.0f;    /* 在线自瞄寻优固化 (Test C) */
static const fp32 g_pitch_k2       = 0.95f;    /* 避开 15Hz 延迟自激区 */
static const fp32 g_pitch_ff_scale = 0.8f;     /* 自瞄速度前馈缩放 */
static const fp32 g_pitch_ki       = 4.0f;     /* 积分增益 N·m/(rad·s) */
static const fp32 g_pitch_i_max    = 0.5f;     /* 积分限幅 N·m */
static const fp32 g_pitch_g_cos    = -0.506f;  /* 辨识实测水平重力矩 N·m */
static const fp32 g_pitch_acc_ff   = 0.0f;     /* 视觉加速度前馈系数 */
static const fp32 g_pitch_u_max    = 3.0f;     /* 输出力矩限幅 N·m */

static fp32 pitch_lqr_integral     = 0.0f;

// motor enconde value format, range[0-8191]
// 电机编码值规整 0—8191
#define ecd_format(ecd)         \
    {                           \
        if ((ecd) > ECD_RANGE)  \
            (ecd) -= ECD_RANGE; \
        else if ((ecd) < 0)     \
            (ecd) += ECD_RANGE; \
    }

#if INCLUDE_uxTaskGetStackHighWaterMark
uint32_t gimbal_high_water;
#endif

#define YAW_KT             0.741f    /*转矩常量*/
#define YAW_LQR_B          47.07f    /* b = Kt/J [rad/s^2 per A] */
#define YAW_LQR_WN         50.0f     /* 闭环自然频率 rad/s = 3.18 Hz */
#define YAW_LQR_ZETA       1.0f      /* 阻尼比, 1.0 = 无超调 */
#define YAW_LQR_I_MAX      3.0f      /* 电流限幅 A (GM6020 满量程 3A) */

#define YAW_LQR_K1         (YAW_LQR_WN * YAW_LQR_WN / YAW_LQR_B)      /* 8.50 A/rad */
#define YAW_LQR_K2         (2.0f * YAW_LQR_ZETA * YAW_LQR_WN / YAW_LQR_B) /* 0.85 A/(rad/s) */
/**
 * @brief          初始化"gimbal_control"变量，包括pid初始化， 遥控器指针初始化，云台电机指针初始化，陀螺仪角度指针初始化
 * @param[out]     init:"gimbal_control"变量指针.
 * @retval         none
 */
static void gimbal_init(gimbal_control_t* init);

/**
 * @brief          设置云台控制模式，主要在'gimbal_behaviour_mode_set'函数中改变
 * @param[out]     gimbal_set_mode:"gimbal_control"变量指针.
 * @retval         none
 */
static void gimbal_set_mode(gimbal_control_t* set_mode);

/**
 * @brief          底盘测量数据更新，包括电机速度，欧拉角度，机器人速度
 * @param[out]     gimbal_feedback_update:"gimbal_control"变量指针.
 * @retval         none
 */
static void gimbal_feedback_update(gimbal_control_t* feedback_update);

/**
 * @brief          云台模式改变，有些参数需要改变，例如控制yaw角度设定值应该变成当前yaw角度
 * @param[out]     mode_change:"gimbal_control"变量指针.
 * @retval         none
 */
static void gimbal_mode_change_control_transit(gimbal_control_t* mode_change);

/**
 * @brief          计算ecd与offset_ecd之间的相对角度
 * @param[in]      ecd: 电机当前编码
 * @param[in]      offset_ecd: 电机中值编码
 * @retval         相对角度，单位rad
 */
static fp32 motor_ecd_to_angle_change(uint16_t ecd, uint16_t offset_ecd);

/**
 * @brief          设置云台控制设定值，控制值是通过gimbal_behaviour_control_set函数设置的
 * @param[out]     gimbal_set_control:"gimbal_control"变量指针.
 * @retval         none
 */
static void gimbal_set_control(gimbal_control_t* set_control);

/**
 * @brief          控制循环，根据控制设定值，计算电机电流值，进行控制
 * @param[out]     gimbal_control_loop:"gimbal_control"变量指针.
 * @retval         none
 */
static void gimbal_control_loop(gimbal_control_t* control_loop);

/**
 * @brief          云台控制模式:GIMBAL_MOTOR_INIT
 * @param[out]     gimbal_motor:yaw电机或者pitch电机
 * @retval         none
 */
static void gimbal_motor_init_angle_control(gimbal_motor_t* gimbal_motor);

/**
 * @brief          云台控制模式:GIMBAL_MOTOR_GYRO，使用陀螺仪计算的欧拉角进行控制
 * @param[out]     gimbal_motor:yaw电机或者pitch电机
 * @retval         none
 */
static void gimbal_motor_absolute_angle_control(gimbal_motor_t* gimbal_motor);

/**
 * @brief          云台控制模式:GIMBAL_MOTOR_ENCONDE，使用编码相对角进行控制
 * @param[out]     gimbal_motor:yaw电机或者pitch电机
 * @retval         none
 */
static void gimbal_motor_relative_angle_control(gimbal_motor_t* gimbal_motor);

/**
 * @brief          云台控制模式:GIMBAL_MOTOR_RAW，电流值直接发送到CAN总线.
 * @param[out]     gimbal_motor:yaw电机或者pitch电机
 * @retval         none
 */
static void gimbal_motor_raw_angle_control(gimbal_motor_t* gimbal_motor);

/**
 * @brief          在GIMBAL_MOTOR_GYRO模式，限制角度设定,防止超过最大
 * @param[out]     gimbal_motor:yaw电机或者pitch电机
 * @retval         none
 */
static void gimbal_absolute_angle_limit(gimbal_motor_t* gimbal_motor, fp32 add);

/**
 * @brief          在GIMBAL_MOTOR_ENCONDE模式，限制角度设定,防止超过最大
 * @param[out]     gimbal_motor:yaw电机或者pitch电机
 * @retval         none
 */
static void gimbal_relative_angle_limit(gimbal_motor_t* gimbal_motor, fp32 add);

/**
 * @brief 云台二阶线性控制器初始化
 *
 * @param controller 云台二阶线性控制器结构体
 * @param k_feed_forward 前馈系数
 * @param k_angle_error 角度误差系数
 * @param k_angle_speed 角速度系数
 * @param max_out 最大输出值
 * @param min_out 最小输出值
 */
static void gimbal_motor_second_order_linear_controller_init(gimbal_motor_second_order_linear_controller_t* controller,
                                                             fp32 k_feed_forward, fp32 k_angle_error,
                                                             fp32 k_angle_speed, fp32 max_out, fp32 min_out);

/**
 * @brief 云台二阶线性控制器计算
 *

 * @param controller 云台二阶线性控制器结构体
 * @param set_angle 角度设置值
 * @param cur_angle 当前角度
 * @param cur_angle_speed 当前角速度
 * @param cur_current 当前电流
 * @return 返回系统输入 即电机电流值
 */
static fp32 gimbal_motor_second_order_linear_controller_calc(gimbal_motor_second_order_linear_controller_t* controller,
                                                             fp32 set_angle, fp32 cur_angle, fp32 cur_angle_speed,
                                                             fp32 cur_current);

void gimbal_keep_alive(gimbal_control_t* keep_alive);

void FSM_TIM_Calculate_PeriodElapsedCallback_Avoid(FSM_t* FSM);

void FSM_TIM_Calculate_PeriodElapsedCallback_Avoid_Pitch(FSM_t* FSM);


extern chassis_move_t chassis_move;
//云台任务结构体
gimbal_control_t gimbal_control;
extern uint8_t Motor_Status[15];
uint32_t GIMBAL_DWT_Count = 0;

cSMC pitch_smc;

/**
 * @brief          云台任务，间隔 GIMBAL_CONTROL_TIME 1ms
 * @param[in]      pvParameters: 空
 * @retval         none
 */
float add = 0;

void Gimbal_Task(void const* argument)
{
    // 等待陀螺仪任务更新陀螺仪数据
    // wait a time
    vTaskDelay(GIMBAL_TASK_INIT_TIME);

    // gimbal init
    // 云台初始化
    gimbal_init(&gimbal_control);

    gimbal_feedback_update(&gimbal_control); // 云台数据反馈
    PID_Set_Integral_Error(&gimbal_control.gimbal_second_yaw_GM6020.GM6020.PID_Angle, 0.0f);
    PID_Set_Integral_Error(&gimbal_control.gimbal_second_yaw_GM6020.GM6020.PID_Omega, 0.0f);
    while (1)
    {
        gimbal_set_mode(&gimbal_control); // 设置云台控制模式
        gimbal_mode_change_control_transit(&gimbal_control); // 控制模式切换 控制数据过渡
        gimbal_feedback_update(&gimbal_control); // 云台数据反馈
        gimbal_set_control(&gimbal_control); // 设置云台控制量
        gimbal_control_loop(&gimbal_control); // 云台控制计算
        gimbal_output_to_motor(&gimbal_control);
        gimbal_keep_alive(&gimbal_control); // 判断电机是否都上线
        // Motor_DM_Normal_CAN_Send_Enable(&gimbal_control.gimbal_pitch_j4310.dm_gimbal_motor);
        //FSM_TIM_Calculate_PeriodElapsedCallback_Avoid(&gimbal_control.FSM);
        //FSM_TIM_Calculate_PeriodElapsedCallback_Avoid_Pitch(&gimbal_control.FSM_Pitch);
        // if (gimbal_control.gimbal_pitch_j4310.dm_gimbal_motor.enable_flag == false)
        // {
        //     Motor_DM_Normal_CAN_Send_Disable(&gimbal_control.gimbal_pitch_j4310.dm_gimbal_motor);
        // }
        osDelay(1);
    }
}

/**
 * @brief          返回yaw 电机数据指针
 * @param[in]      none
 * @retval         yaw电机指针
 */
const gimbal_motor_t* get_yaw_motor_point(void)
{
    return &gimbal_control.gimbal_second_yaw_GM6020;
}

/**
 * @brief          返回pitch 电机数据指针
 * @param[in]      none
 * @retval         pitch
 */
const gimbal_motor_t* get_pitch_motor_point(void)
{
    return &gimbal_control.gimbal_pitch_j4310;
}

/**
 * @brief          初始化"gimbal_control"变量，包括pid初始化， 遥控器指针初始化，云台电机指针初始化，陀螺仪角度指针初始化
 * @param[out]     init:"gimbal_control"变量指针.
 * @retval         none
 */
static void gimbal_init(gimbal_control_t* init)
{
    const static fp32 yaw_increment_error_pid[3] = {
        0.6545,
        0.02,
        0.15
    };
    const static fp32 pitch_increment_error_pid[3] = {
        0.8,
        0.01,
        0
    };

    const static fp32 gimbal_yaw_auto_scan_order_filter[1] = {GIMBAL_YAW_AUTO_SCAN_NUM};
    const static fp32 gimbal_pitch_auto_scan_order_filter[1] = {GIMBAL_PITCH_AUTO_SCAN_NUM};

    // 给底盘跟随云台模式用的
    gimbal_control.gimbal_second_yaw_GM6020.zero_ecd_flag = GIMBAL_YAW_LAST_OFFSET_ENCODE;
    gimbal_control.gimbal_second_yaw_GM6020.last_zero_ecd = GIMBAL_YAW_LAST_OFFSET_ENCODE;

    // 云台计算相对角用
    gimbal_control.gimbal_second_yaw_GM6020.frist_ecd = GIMBAL_YAW_OFFSET_ENCODE;

    // 陀螺仪数据指针获取
    init->gimbal_INS_point = get_INS_point();
    // 遥控器数据指针获取
    init->gimbal_rc_ctrl = get_remote_control_point();
    // 获取上位机视觉数据指针
    init->gimbal_vision_point = get_vision_gimbal_point();
    // 获取VT13数据指针
    init->gimbal_vt13_ctrl = get_VT13_rc_control_point();
    // VT13遥控器指针
    // 获取自动移动结构体
    // init->auto_move_point = get_auto_move_point();
    // 获取云台跟随指针
    // init->vision_target_follow_state = get_vision_target_follow_point();

    // 初始化电机模式
    init->gimbal_second_yaw_GM6020.gimbal_motor_mode = init->gimbal_second_yaw_GM6020.last_gimbal_motor_mode =
        GIMBAL_MOTOR_RAW;
    init->gimbal_pitch_j4310.gimbal_motor_mode = init->gimbal_pitch_j4310.last_gimbal_motor_mode = GIMBAL_MOTOR_RAW;

    //初始化云台电机二阶控制器
    gimbal_motor_second_order_linear_controller_init(
        &init->gimbal_second_yaw_GM6020.gimbal_motor_second_order_linear_controller, YAW_FEED_FORWARD, K_YAW_ANGLE_ERROR,
        K_YAW_ANGLE_SPEED, YAW_MAX_OUT, YAW_MIX_OUT);
    gimbal_motor_second_order_linear_controller_init(
        &init->gimbal_pitch_j4310.gimbal_motor_second_order_linear_controller, PITCH_FEED_FORWARD, K_PITCH_ANGLE_ERROR,
        K_PITCH_ANGLE_SPEED, PITCH_MAX_OUT, PITCH_MIX_OUT);

    Motor_DM_Normal_Init(&init->gimbal_pitch_j4310.dm_gimbal_motor, &hfdcan2, 0x11, 0x01, Motor_DM_Control_Method_NORMAL_MIT,4 * PI, 30.0f, 10.0f, 3.0f);

    //达妙电机初始化
    Motor_GM6020_Init(&init->gimbal_second_yaw_GM6020.GM6020, &hfdcan1, CAN_Motor_ID_0x205, Motor_DJI_Control_Method_GYRO_ANGLE,
                      -5400, Motor_DJI_Power_Limit_Status_ENABLE, Motor_DJI_GM6020_Driver_Version_2023, 24.0f, 3.0f);
    // Motor_DM_1_To_4_Init(&init->gimbal_pitch_j4310.dm_gimbal_1_To_4motor, &hfdcan2, Motor_DM_ID_0x305,
    //                      Motor_DM_Control_Method_1_TO_4_GYRO_ANGLE_PITCH, 0, 10.261194f);
    // Motor_DM_1_To_4_Init(&init->gimbal_second_yaw_j4310.dm_gimbal_1_To_4motor, &hfdcan3, Motor_DM_ID_0x305,
    //                      Motor_DM_Control_Method_1_TO_4_GYRO_ANGLE_YAW, 0, 10.261194f);

    // 云台数据更新
    gimbal_feedback_update(init);

    // yaw轴电机初始化
    init->gimbal_second_yaw_GM6020.absolute_angle_set = init->gimbal_second_yaw_GM6020.absolute_angle;
    init->gimbal_second_yaw_GM6020.relative_angle_set = init->gimbal_second_yaw_GM6020.GM6020.Rx_Data.Now_Angle;
    init->gimbal_second_yaw_GM6020.motor_gyro_set = init->gimbal_second_yaw_GM6020.motor_gyro;
    // pitch轴电机初始化
    init->gimbal_pitch_j4310.absolute_angle_set = init->gimbal_pitch_j4310.absolute_angle;
    init->gimbal_pitch_j4310.relative_angle_set = init->gimbal_pitch_j4310.relative_angle;
    init->gimbal_pitch_j4310.motor_gyro_set = init->gimbal_pitch_j4310.motor_gyro;

    //初始化云台自动扫描低通滤波
    first_order_filter_init(&init->gimbal_auto_scan.pitch_auto_scan_first_order_filter, GIMBAL_CONTROL_TIME,
                            gimbal_pitch_auto_scan_order_filter);
    first_order_filter_init(&init->gimbal_auto_scan.yaw_auto_scan_first_order_filter, GIMBAL_CONTROL_TIME,
                            gimbal_yaw_auto_scan_order_filter);

    // 初始化云台自动扫描结构体的扫描范围
    init->gimbal_auto_scan.pitch_range = PITCH_SCAN_RANGE;
    init->gimbal_auto_scan.yaw_range = YAW_SCAN_RANGE;
    // 初始化云台自动扫描周期
    init->gimbal_auto_scan.scan_pitch_frequency = PITCH_SCAN_FREQUENCY;
    init->gimbal_auto_scan.scan_yaw_frequency = YAW_SCAN_FREQUENCY;
    //获取云台自动扫描初始化时间
    init->gimbal_auto_scan.scan_begin_time = TIME_MS_TO_S(HAL_GetTick());
    init->gimbal_auto_scan.scan_transit_time = 0.0f;
    //pitch轴扫描中心值
    //init->gimbal_auto_scan.pitch_center_value = init->gimbal_auto_scan.pitch_range;
    init->gimbal_auto_scan.pitch_center_value = PITCH_CENTER_VAL;
    init->gimbal_auto_scan.yaw_center_value = -0.1f;

    //ESO状态观测器
    init->gimbal_pitch_j4310.theta_prediction = 0.0f;
    init->gimbal_pitch_j4310.omega_prediction = 0.0f;
    init->gimbal_pitch_j4310.disturbance_prediction = 0.0f;
    init->gimbal_pitch_j4310.theta_prediction_last = 0.0f;
    init->gimbal_pitch_j4310.omega_prediction_last = 0.0f;
    init->gimbal_pitch_j4310.disturbance_prediction_last = 0.0f;

    init->gimbal_pitch_j4310.w0 = 15;
    init->gimbal_pitch_j4310.I = 0.00828f; /* 实测 Pitch 转动惯量 (g_pitch_id.j_kg_m2, 原 0.09f) */

    init->gimbal_second_yaw_GM6020.theta_prediction = 0.0f;
    init->gimbal_second_yaw_GM6020.omega_prediction = 0.0f;
    init->gimbal_second_yaw_GM6020.disturbance_prediction = 0.0f;
    init->gimbal_second_yaw_GM6020.theta_prediction_last = 0.0f;
    init->gimbal_second_yaw_GM6020.omega_prediction_last = 0.0f;
    init->gimbal_second_yaw_GM6020.disturbance_prediction_last = 0.0f;

    init->gimbal_second_yaw_GM6020.w0 = 50.0f;
    init->gimbal_second_yaw_GM6020.I = 0.0226f; /* 实测高频转动惯量 (4轮均值 ~0.0226 kg·m^2, 原 0.01574) */

    // 设置pitch轴相对角最大值
    init->gimbal_pitch_j4310.max_relative_angle = 0.44f;
    init->gimbal_pitch_j4310.min_relative_angle = 0.11f;
    init->gimbal_pitch_j4310.max_absolute_angle = 0.35f;//0.2f;//0.30f;//0.35f;
    init->gimbal_pitch_j4310.min_absolute_angle = -0.45f;//-0.2f;//-0.33f;//-0.45f;
    init->gimbal_second_yaw_GM6020.max_absolute_angle = 0.33f;
    init->gimbal_second_yaw_GM6020.min_absolute_angle = -0.33f;
    init->gimbal_second_yaw_GM6020.max_relative_angle = 0.6f;
    init->gimbal_second_yaw_GM6020.min_relative_angle = -0.8f;

    //Pitch轴PID角度环PID
    PID_Init(&init->gimbal_pitch_j4310.PID_Angle,
        Pitch_ANGLE_PID_KP,
        Pitch_ANGLE_PID_KI,
        Pitch_ANGLE_PID_KD,
        Pitch_ANGLE_PID_KF,
        Pitch_ANGLE_PID_MAX_IOUT,
        Pitch_ANGLE_PID_MAX_OUT,
        0.001f,
        Pitch_ANGLE_PID_DEAD_ZONE,
        Pitch_ANGLE_I_Variable_Speed_A,
        Pitch_ANGLE_I_Variable_Speed_B,
        Pitch_ANGLE_I_Separate_Threshold,
        PID_D_First_DISABLE);
    //Pitch轴PID角速度环PID
    PID_Init(&init->gimbal_pitch_j4310.PID_Omega,
        Pitch_Speed_PID_KP,
        Pitch_Speed_PID_KI,
        Pitch_Speed_PID_KD,
        Pitch_Speed_PID_KF,
        Pitch_Speed_PID_MAX_IOUT,
        Pitch_Speed_PID_MAX_OUT,
        0.001f,
        Pitch_Speed_PID_DEAD_ZONE,
        Pitch_Speed_I_Variable_Speed_A,
        Pitch_Speed_I_Variable_Speed_B,
        Pitch_Speed_I_Separate_Threshold,
        PID_D_First_DISABLE);


    PID_Init(&init->gimbal_second_yaw_GM6020.GM6020.PID_Angle, Motor_Steer_Angle_PID_KP, Motor_Steer_Angle_PID_KI,
                 Motor_Steer_Angle_PID_KD, Motor_Steer_Angle_PID_KF, Motor_Steer_Angle_PID_MAX_IOUT,
                 Motor_Steer_Angle_PID_MAX_OUT, 0.001f, Motor_Steer_Angle_PID_DEAD_ZONE,
                 Motor_Steer_Angle_I_Variable_Speed_A, Motor_Steer_Angle_I_Variable_Speed_B,
                 Motor_Steer_Angle_I_Separate_Threshold, PID_D_First_DISABLE);
    PID_Init(&init->gimbal_second_yaw_GM6020.GM6020.PID_Omega, Motor_Steer_Omega_PID_KP, Motor_Steer_Omega_PID_KI,
             Motor_Steer_Omega_PID_KD, Motor_Steer_Omega_PID_KF, Motor_Steer_Omega_PID_MAX_IOUT,
             Motor_Steer_Omega_PID_MAX_OUT, 0.001f, Motor_Steer_Omega_PID_DEAD_ZONE,
             Motor_Steer_Omega_I_Variable_Speed_A, Motor_Steer_Omega_I_Variable_Speed_B,
             Motor_Steer_Omega_I_Separate_Threshold, PID_D_First_ENABLE);
    //yaw轴相对角控制PID初始化
    PID_Init(&init->gimbal_second_yaw_GM6020.PID_Relative_Angle, First_YAW_RELATIVE_ANGLE_PID_KP, First_YAW_RELATIVE_ANGLE_PID_KI,
             First_YAW_RELATIVE_ANGLE_PID_KD,
             First_YAW_RELATIVE_ANGLE_PID_KF, First_YAW_RELATIVE_ANGLE_PID_MAX_IOUT, First_YAW_RELATIVE_ANGLE_PID_MAX_OUT, 0.001f,
             First_YAW_RELATIVE_ANGLE_PID_DEAD_ZONE, First_YAW_RELATIVE_ANGLE_I_Variable_Speed_A, First_YAW_RELATIVE_ANGLE_I_Variable_Speed_B,
             First_YAW_RELATIVE_ANGLE_I_Separate_Threshold, PID_D_First_ENABLE);
    //小yaw轴PID角速度环PID
    PID_Init(&init->gimbal_second_yaw_GM6020.PID_Relative_Omega, First_YAW_RELATIVE_Speed_PID_KP, First_YAW_RELATIVE_Speed_PID_KI,
             First_YAW_RELATIVE_Speed_PID_KD,
             First_YAW_RELATIVE_Speed_PID_KF, First_YAW_RELATIVE_Speed_PID_MAX_IOUT, First_YAW_RELATIVE_Speed_PID_MAX_OUT, 0.001f,
             First_YAW_RELATIVE_Speed_PID_DEAD_ZONE, First_YAW_RELATIVE_Speed_I_Variable_Speed_A, First_YAW_RELATIVE_Speed_I_Variable_Speed_B,
             First_YAW_RELATIVE_Speed_I_Separate_Threshold, PID_D_First_ENABLE);
    //yaw轴绝对角控制PID初始化
    PID_Init(&init->gimbal_second_yaw_GM6020.Absloute_Angle_PID, YAW_ABSLOUTE_ANGLE_PID_KP, YAW_ABSLOUTE_ANGLE_PID_KI,
             YAW_ABSLOUTE_ANGLE_PID_KD, YAW_ABSLOUTE_ANGLE_PID_KF, YAW_ABSLOUTE_ANGLE_PID_MAX_IOUT,
             YAW_ABSLOUTE_ANGLE_PID_MAX_OUT, PID_D_T, YAW_ABSLOUTE_ANGLE_PID_DEAD_ZONE,
             YAW_ABSLOUTE_ANGLE_I_Variable_Speed_A, YAW_ABSLOUTE_ANGLE_I_Variable_Speed_B,
             YAW_ABSLOUTE_ANGLE_I_Separate_Threshold, PID_D_First_ENABLE);

    //pitch轴绝对角度控制PID初始化
    // PID_Init(&init->gimbal_pitch_j4310.Absloute_Angle_PID, PITCH_ABSLOUTE_ANGLE_PID_KP, PITCH_ABSLOUTE_ANGLE_PID_KI,
    //          PITCH_ABSLOUTE_ANGLE_PID_KD, PITCH_ABSLOUTE_ANGLE_PID_KF, PITCH_ABSLOUTE_ANGLE_PID_MAX_IOUT,
    //          PITCH_ABSLOUTE_ANGLE_PID_MAX_OUT, PID_D_T, PITCH_ABSLOUTE_ANGLE_PID_DEAD_ZONE,
    //          PITCH_ABSLOUTE_ANGLE_I_Variable_Speed_A, PITCH_ABSLOUTE_ANGLE_I_Variable_Speed_B,
    //          PITCH_ABSLOUTE_ANGLE_I_Separate_Threshold, PID_D_First_DISABLE);

    //小yaw轴PID角度环PID
    PID_Init(&init->gimbal_second_yaw_GM6020.dm_gimbal_1_To_4motor.Angle_PID, Second_YAW_ANGLE_PID_KP,
             Second_YAW_ANGLE_PID_KI, Second_YAW_ANGLE_PID_KD, Second_YAW_ANGLE_PID_KF, Second_YAW_ANGLE_PID_MAX_IOUT,
             Second_YAW_ANGLE_PID_MAX_OUT, 0.001f, Second_YAW_ANGLE_PID_DEAD_ZONE, Second_YAW_ANGLE_I_Variable_Speed_A,
             Second_YAW_ANGLE_I_Variable_Speed_B, Second_YAW_ANGLE_I_Separate_Threshold, PID_D_First_ENABLE);
    //小yaw轴PID角速度环PID
    PID_Init(&init->gimbal_second_yaw_GM6020.dm_gimbal_1_To_4motor.Omega_PID, Second_YAW_Speed_PID_KP,
             Second_YAW_Speed_PID_KI, Second_YAW_Speed_PID_KD, Second_YAW_Speed_PID_KF, Second_YAW_Speed_PID_MAX_IOUT,
             Second_YAW_Speed_PID_MAX_OUT, 0.001f, Second_YAW_Speed_PID_DEAD_ZONE, Second_YAW_Speed_I_Variable_Speed_A,
             Second_YAW_Speed_I_Variable_Speed_B, Second_YAW_Speed_I_Separate_Threshold, PID_D_First_ENABLE);

    //yaw轴自瞄增量PID初始化
    PID_Init(&init->YAW_Increment_Error, YAW_INCREMENT_ERROR_PID_KP, YAW_INCREMENT_ERROR_PID_KI,
             YAW_INCREMENT_ERROR_PID_KD, YAW_INCREMENT_ERROR_PID_KF, YAW_INCREMENT_ERROR_PID_MAX_IOUT,
             YAW_INCREMENT_ERROR_PID_MAX_OUT, PID_D_T, YAW_INCREMENT_ERROR_PID__DEAD_ZONE,
             YAW_INCREMENT_ERROR_I_Variable_Speed_A, YAW_INCREMENT_ERROR_I_Variable_Speed_B,
             YAW_INCREMENT_ERROR_I_Separate_Threshold, PID_D_First_DISABLE);

    //pitch轴自瞄增量PID初始化
    // PID_Init(&init->PITCH_Increment_Error, PITCH_INCREMENT_ERROR_PID_KP, PITCH_INCREMENT_ERROR_PID_KI,
    //          PITCH_INCREMENT_ERROR_PID_KD, PITCH_INCREMENT_ERROR_PID_KF, PITCH_INCREMENT_ERROR_PID_MAX_IOUT,
    //          PITCH_INCREMENT_ERROR_PID_MAX_OUT, PID_D_T, PITCH_INCREMENT_ERROR_PID__DEAD_ZONE,
    //          PITCH_INCREMENT_ERROR_I_Variable_Speed_A, PITCH_INCREMENT_ERROR_I_Variable_Speed_B,
    //          PITCH_INCREMENT_ERROR_I_Separate_Threshold, PID_D_First_DISABLE);

    cSMC_Init(&pitch_smc, SWITCH_SIGMOID, PITCH_SMC_SIGMOID_A);
    cSMC_SetParamSuperTwisting(&pitch_smc,
                               PITCH_SMC_J, PITCH_SMC_C, PITCH_SMC_K,
                               PITCH_SMC_K1, PITCH_SMC_K2,
                               PITCH_SMC_U_MAX, PITCH_SMC_POS_EPS);
    cSMC_Clear(&pitch_smc);

#if GIMBAL_YAW_PRBS_ISID_ENABLE
    {
        PrbsIsidConfig yaw_id_cfg = prbs_isid_default_yaw_config();
        yaw_id_cfg.yaw_travel_max_deg = 20.0f;
        yaw_id_cfg.torque_limit_nm = YAW_LQR_I_MAX * YAW_KT;
        yaw_id_cfg.loop_reaction_reserve_nm = 0.6f;
        yaw_id_cfg.prbs_amp_min_nm = 0.15f;
        yaw_id_cfg.prbs_amp_max_nm = 0.55f;
        prbs_isid_init(&g_yaw_id, &yaw_id_cfg);
        prbs_isid_set_enable(&g_yaw_id, 0U);
    }
#endif

#if GIMBAL_PITCH_PRBS_ISID_ENABLE
    {
        PrbsIsidConfig pitch_id_cfg = prbs_isid_default_pitch_config();
        pitch_id_cfg.start_min_deg = -12.0f;
        pitch_id_cfg.start_max_deg = 12.0f;
        pitch_id_cfg.abort_min_deg = -22.0f;
        pitch_id_cfg.abort_max_deg = 18.0f;
        pitch_id_cfg.torque_limit_nm = 3.0f;
        pitch_id_cfg.loop_reaction_reserve_nm = 0.8f;
        pitch_id_cfg.prbs_amp_min_nm = 0.15f;
        pitch_id_cfg.prbs_amp_max_nm = 0.60f;
        prbs_isid_init(&g_pitch_id, &pitch_id_cfg);
        prbs_isid_set_enable(&g_pitch_id, 0U);
    }
#endif

    FSM_Init(&init->FSM, 4, Normal);
    FSM_Init(&init->FSM_Pitch, 4, Normal);

    Can_Chassis_Speed_Data_Init(&can_speed, &hfdcan3, 0x230);
    Can_Control_Data_Init(&can_comm, &hfdcan3, 0x220);
    Can_Referee_Data_Init(&Can_Referee, &hfdcan3, 0x209);

    // Motor_DM_Normal_CAN_Send_Enable(&init->gimbal_pitch_j4310.dm_gimbal_motor);

}

/**
 * @brief          设置云台控制模式，主要在'gimbal_behaviour_mode_set'函数中改变
 * @param[out]     gimbal_set_mode:"gimbal_control"变量指针.
 * @retval         none
 */
static void  gimbal_set_mode(gimbal_control_t* set_mode)
{
    if (set_mode == NULL)
    {
        return;
    }
    gimbal_behaviour_mode_set(set_mode);
}

/**
 * @brief          底盘测量数据更新，包括电机速度，欧拉角度，机器人速度
 * @param[out]     gimbal_feedback_update:"gimbal_control"变量指针.
 * @retval         none
 */
static void gimbal_feedback_update(gimbal_control_t* feedback_update)
{
    if (feedback_update == NULL)
    {
        return;
    }
    // 云台数据更新
    feedback_update->gimbal_pitch_j4310.absolute_angle = feedback_update->gimbal_INS_point->Pitch;
    feedback_update->gimbal_pitch_j4310.relative_angle = Math_Modulus_Normalization(
        feedback_update->gimbal_pitch_j4310.dm_gimbal_motor.Rx_Data.Now_Angle, 2 * PI);
    feedback_update->gimbal_pitch_j4310.motor_gyro = feedback_update->gimbal_INS_point->Gyro[0];

    feedback_update->gimbal_second_yaw_GM6020.absolute_angle = feedback_update->gimbal_INS_point->Yaw;
    feedback_update->gimbal_second_yaw_GM6020.relative_angle = Math_Modulus_Normalization(
        feedback_update->gimbal_second_yaw_GM6020.GM6020.Rx_Data.Now_Angle, 2 * PI);
    //实时获取绝对角最大值
    feedback_update->gimbal_second_yaw_GM6020.max_absolute_angle = feedback_update->gimbal_INS_point->Yaw + feedback_update->gimbal_second_yaw_GM6020.
        max_relative_angle - feedback_update->gimbal_second_yaw_GM6020.relative_angle;
    feedback_update->gimbal_second_yaw_GM6020.min_absolute_angle = feedback_update->gimbal_INS_point->Yaw - feedback_update->gimbal_second_yaw_GM6020.
        relative_angle + feedback_update->gimbal_second_yaw_GM6020.min_relative_angle;
    //实时获取绝对角中值
    // feedback_update->gimbal_auto_scan.yaw_center_value = Math_Modulus_Normalization(feedback_update->gimbal_second_yaw_GM6020.absolute_angle -
    //     feedback_update->gimbal_second_yaw_GM6020.relative_angle, 2 * PI);

    //ESO观测器
    fp32 dt = DWT_GetDeltaT(&GIMBAL_DWT_Count);
    feedback_update->gimbal_pitch_j4310.dt = dt;
    fp32 z1 = feedback_update->gimbal_pitch_j4310.theta_prediction;
    fp32 z1_l = feedback_update->gimbal_pitch_j4310.theta_prediction_last;
    fp32 z2_l = feedback_update->gimbal_pitch_j4310.omega_prediction_last;
    fp32 z3_l = feedback_update->gimbal_pitch_j4310.disturbance_prediction_last;
    fp32 w0 = feedback_update->gimbal_pitch_j4310.w0;
    fp32 e = z1 - feedback_update->gimbal_INS_point->Pitch;
    fp32 u_out = feedback_update->gimbal_pitch_j4310.dm_gimbal_motor.Control_Torque;

    feedback_update->gimbal_pitch_j4310.theta_prediction = z1_l + (z2_l - 3 * w0 * e) * dt;
    feedback_update->gimbal_pitch_j4310.omega_prediction = z2_l + (z3_l + u_out / feedback_update->gimbal_pitch_j4310.I - 3 * w0 * w0 * e) * dt;
    feedback_update->gimbal_pitch_j4310.disturbance_prediction = z3_l - (w0 * w0 * w0 * e) * dt;
    feedback_update->gimbal_pitch_j4310.theta_prediction_last = feedback_update->gimbal_pitch_j4310.theta_prediction;
    feedback_update->gimbal_pitch_j4310.omega_prediction_last = feedback_update->gimbal_pitch_j4310.omega_prediction;
    feedback_update->gimbal_pitch_j4310.disturbance_prediction_last = feedback_update->gimbal_pitch_j4310.disturbance_prediction;


    //fp32 dt_yaw = DWT_GetDeltaT(&GIMBAL_DWT_Count);
    feedback_update->gimbal_second_yaw_GM6020.dt = dt;
    fp32 z1_yaw = Math_Modulus_Normalization(feedback_update->gimbal_second_yaw_GM6020.theta_prediction,2.0f * PI);
    fp32 z1_l_yaw = feedback_update->gimbal_second_yaw_GM6020.theta_prediction_last;
    fp32 z2_l_yaw = feedback_update->gimbal_second_yaw_GM6020.omega_prediction_last;
    fp32 z3_l_yaw = feedback_update->gimbal_second_yaw_GM6020.disturbance_prediction_last;
    fp32 w0_yaw = feedback_update->gimbal_second_yaw_GM6020.w0;
    Math_Constrain(&w0_yaw, 5.0f, 60.0f);
    feedback_update->gimbal_second_yaw_GM6020.w0 = w0_yaw;
    fp32 e_yaw = z1_yaw - feedback_update->gimbal_INS_point->Yaw;
    if (e_yaw > PI) {
        e_yaw =  e_yaw - 2.0f * PI ;
    }
    else if (e_yaw < -PI) {
        e_yaw =  e_yaw + 2.0f * PI ;
    }
    fp32 u_out_yaw = feedback_update->gimbal_second_yaw_GM6020.GM6020.Out / GM6020_Current_To_Out;

    feedback_update->gimbal_second_yaw_GM6020.theta_prediction = z1_l_yaw + (z2_l_yaw - 3 * w0_yaw * e_yaw) * dt;
    feedback_update->gimbal_second_yaw_GM6020.omega_prediction = z2_l_yaw + (z3_l_yaw + YAW_KT * u_out_yaw / feedback_update->gimbal_second_yaw_GM6020.I - 3 * w0_yaw * w0_yaw * e_yaw) * dt;
    feedback_update->gimbal_second_yaw_GM6020.disturbance_prediction = z3_l_yaw - (w0_yaw * w0_yaw * w0_yaw * e_yaw) * dt;
    feedback_update->gimbal_second_yaw_GM6020.theta_prediction_last = feedback_update->gimbal_second_yaw_GM6020.theta_prediction;
    feedback_update->gimbal_second_yaw_GM6020.omega_prediction_last = feedback_update->gimbal_second_yaw_GM6020.omega_prediction;
    feedback_update->gimbal_second_yaw_GM6020.disturbance_prediction_last = feedback_update->gimbal_second_yaw_GM6020.disturbance_prediction;

    PID_Set_Integral_Error(&gimbal_control.gimbal_second_yaw_GM6020.GM6020.PID_Angle, 0.0f);
    PID_Set_Integral_Error(&gimbal_control.gimbal_second_yaw_GM6020.GM6020.PID_Omega, 0.0f);
    // feedback_update->gimbal_yaw_j8009.relative_angle = motor_ecd_to_angle_change(feedback_update->gimbal_yaw_motor.gimbal_motor_measure->ecd, feedback_update->gimbal_yaw_motor.frist_ecd);
    // feedback_update->gimbal_yaw_j8009.motor_gyro = arm_cos_f32(feedback_update->gimbal_pitch_motor.relative_angle) * (feedback_update->gimbal_INS_point->Gyro[Z]) - arm_sin_f32(feedback_update->gimbal_pitch_motor.relative_angle) * (feedback_update->gimbal_INS_point->Gyro[X]);
}

/**
 * @brief          calculate the relative angle between ecd and offset_ecd
 * @param[in]      ecd: motor now encode
 * @param[in]      offset_ecd: gimbal offset encode
 * @retval         relative angle, unit rad
 */
/**
 * @brief          计算ecd与offset_ecd之间的相对角度
 * @param[in]      ecd: 电机当前编码
 * @param[in]      offset_ecd: 电机中值编码
 * @retval         相对角度，单位rad
 */
static fp32 motor_ecd_to_angle_change(uint16_t ecd, uint16_t offset_ecd)
{
    fp32 relative_ecd = ecd - offset_ecd;

    if (relative_ecd > HALF_ECD_RANGE)
    {
        relative_ecd -= ECD_RANGE;
    }
    else if (relative_ecd < -HALF_ECD_RANGE)
    {
        relative_ecd += ECD_RANGE;
    }

    return relative_ecd * MOTOR_ECD_TO_RAD;
}

/**
 * @brief          when gimbal mode change, some param should be changed, suan as  yaw_set should be new yaw
 * @param[out]     gimbal_mode_change: "gimbal_control" valiable point
 * @retval         none
 */
/**
 * @brief          云台模式改变，有些参数需要改变，例如控制yaw角度设定值应该变成当前yaw角度
 * @param[out]     gimbal_mode_change:"gimbal_control"变量指针.
 * @retval         none
 */
static void gimbal_mode_change_control_transit(gimbal_control_t* gimbal_mode_change)
{
    if (gimbal_mode_change == NULL)
    {
        return;
    }
    // yaw电机状态机切换保存数据
    if (gimbal_mode_change->gimbal_second_yaw_GM6020.last_gimbal_motor_mode != GIMBAL_MOTOR_INIT && gimbal_mode_change->
        gimbal_second_yaw_GM6020.gimbal_motor_mode == GIMBAL_MOTOR_INIT)
    {
        // gimbal_mode_change->gimbal_second_yaw_j4310.dm_gimbal_1_To_4motor.Target_Angle = 0.0f;
        gimbal_mode_change->gimbal_second_yaw_GM6020.absolute_angle_set = gimbal_mode_change->
            gimbal_INS_point->Yaw;

        // Motor_DM_Normal_CAN_Send_Enable(&gimbal_mode_change->gimbal_pitch_j4310.dm_gimbal_motor);
        PID_Set_Integral_Error(&gimbal_control.gimbal_second_yaw_GM6020.PID_Angle,0.0f);
        PID_Set_Integral_Error(&gimbal_control.gimbal_second_yaw_GM6020.PID_Omega,0.0f);
        g_yaw_integral = 0.0f;
    }
    else if (gimbal_mode_change->gimbal_second_yaw_GM6020.last_gimbal_motor_mode != GIMBAL_MOTOR_RAW &&
        gimbal_mode_change->gimbal_second_yaw_GM6020.gimbal_motor_mode == GIMBAL_MOTOR_RAW)
    {
        gimbal_mode_change->gimbal_second_yaw_GM6020.absolute_angle_set = gimbal_mode_change->gimbal_second_yaw_GM6020.
            current_set = gimbal_mode_change->gimbal_INS_point->Yaw;

        // Motor_DM_Normal_CAN_Send_Disable(&gimbal_mode_change->gimbal_second_yaw_j4310.dm_gimbal_motor);


        PID_Set_Integral_Error(&gimbal_control.gimbal_second_yaw_GM6020.PID_Angle,0.0f);
        PID_Set_Integral_Error(&gimbal_control.gimbal_second_yaw_GM6020.PID_Omega,0.0f);
        g_yaw_integral = 0.0f;
    }
    else if (gimbal_mode_change->gimbal_second_yaw_GM6020.last_gimbal_motor_mode != GIMBAL_MOTOR_GYRO &&
        gimbal_mode_change->gimbal_second_yaw_GM6020.gimbal_motor_mode == GIMBAL_MOTOR_GYRO)
    {
        gimbal_mode_change->gimbal_second_yaw_GM6020.absolute_angle_set = gimbal_mode_change->gimbal_second_yaw_GM6020.
            current_set = gimbal_mode_change->gimbal_INS_point->Yaw;

        PID_Set_Integral_Error(&gimbal_control.gimbal_second_yaw_GM6020.PID_Angle,0.0f);
        PID_Set_Integral_Error(&gimbal_control.gimbal_second_yaw_GM6020.PID_Omega,0.0f);
        g_yaw_integral = 0.0f;
    }
    else if (gimbal_mode_change->gimbal_second_yaw_GM6020.last_gimbal_motor_mode != GIMBAL_MOTOR_ENCONDE &&
        gimbal_mode_change->gimbal_second_yaw_GM6020.gimbal_motor_mode == GIMBAL_MOTOR_ENCONDE)
    {
        gimbal_mode_change->gimbal_second_yaw_GM6020.relative_angle_set = gimbal_mode_change->gimbal_second_yaw_GM6020.
            relative_angle;
    }
    gimbal_mode_change->gimbal_second_yaw_GM6020.last_gimbal_motor_mode = gimbal_mode_change->gimbal_second_yaw_GM6020.
        gimbal_motor_mode;

    // pitch电机状态机切换保存数据
    if (gimbal_mode_change->gimbal_pitch_j4310.last_gimbal_motor_mode != GIMBAL_MOTOR_INIT && gimbal_mode_change->
        gimbal_pitch_j4310.gimbal_motor_mode == GIMBAL_MOTOR_INIT)
    {
        gimbal_mode_change->gimbal_pitch_j4310.dm_gimbal_motor.Control_Angle = 0.1f;
        Motor_DM_Normal_CAN_Send_Disable(&gimbal_mode_change->gimbal_pitch_j4310.dm_gimbal_motor);
        gimbal_mode_change->gimbal_pitch_j4310.dm_gimbal_motor.enable_flag = false;
    }
    if (gimbal_mode_change->gimbal_pitch_j4310.last_gimbal_motor_mode != GIMBAL_MOTOR_RAW && gimbal_mode_change->
        gimbal_pitch_j4310.gimbal_motor_mode == GIMBAL_MOTOR_RAW)
    {
        Motor_DM_Normal_CAN_Send_Disable(&gimbal_mode_change->gimbal_pitch_j4310.dm_gimbal_motor);
        gimbal_mode_change->gimbal_pitch_j4310.dm_gimbal_motor.enable_flag = false;
        pitch_lqr_integral = 0.0f;
    }
    else if (gimbal_mode_change->gimbal_pitch_j4310.last_gimbal_motor_mode != GIMBAL_MOTOR_GYRO && gimbal_mode_change->
        gimbal_pitch_j4310.gimbal_motor_mode == GIMBAL_MOTOR_GYRO)
    {
        Motor_DM_Normal_CAN_Send_Enable(&gimbal_mode_change->gimbal_pitch_j4310.dm_gimbal_motor);
        gimbal_mode_change->gimbal_pitch_j4310.dm_gimbal_motor.enable_flag = true;
        gimbal_mode_change->gimbal_pitch_j4310.absolute_angle_set = gimbal_mode_change->gimbal_INS_point->Pitch;
        pitch_lqr_integral = 0.0f;
    }
    else if (gimbal_mode_change->gimbal_pitch_j4310.last_gimbal_motor_mode != GIMBAL_MOTOR_ENCONDE && gimbal_mode_change
        ->gimbal_pitch_j4310.gimbal_motor_mode == GIMBAL_MOTOR_ENCONDE)
    {
        Motor_DM_Normal_CAN_Send_Disable(&gimbal_mode_change->gimbal_pitch_j4310.dm_gimbal_motor);
        gimbal_mode_change->gimbal_pitch_j4310.dm_gimbal_motor.enable_flag = false;
        gimbal_mode_change->gimbal_pitch_j4310.relative_angle_set = gimbal_mode_change->gimbal_pitch_j4310.
            relative_angle;
    }

    gimbal_mode_change->gimbal_pitch_j4310.last_gimbal_motor_mode = gimbal_mode_change->gimbal_pitch_j4310.
        gimbal_motor_mode;
}

/**
 * @brief          set gimbal control set-point, control set-point is set by "gimbal_behaviour_control_set".
 * @param[out]     gimbal_set_control: "gimbal_control" valiable point
 * @retval         none
 */
/**
 * @brief          设置云台控制设定值，控制值是通过gimbal_behaviour_control_set函数设置的
 * @param[out]     gimbal_set_control:"gimbal_control"变量指针.
 * @retval         none
 */
fp32 add_yaw_angle = 0.0f;
fp32 add_pitch_angle = 0.0f;

/* RC.sw[2] 阶跃测试开关，声明和默认值见 gimbal_task.h */
bool pitch_step_test_enable = PITCH_STEP_TEST_DEFAULT;

static void gimbal_set_control(gimbal_control_t* set_control)
{
    static uint8_t last_sw2 = 0;        /* 上一次的 sw[2] 档位 */
    static uint8_t sw2_init = 0;        /* 是否已经读到过有效档位 */
    static fp32 pitch_sweep_dir = 1.0f; /* pitch 往返方向：+1 让 Pitch 增大，-1 反之 */
    uint8_t sw2;

    if (set_control == NULL)
    {
        return;
    }

    gimbal_behaviour_control_set(&add_yaw_angle, &add_pitch_angle, set_control);

    /* RC.sw[2] 每跳变一次触发一次 pitch 阶跃（步长固定 π/6）：
     *   pitch_step_test_enable 使能时，Pitch 目标角走 π/6，到软限位就停住，
     *   头真的到位之后下一次拨动才反向；关闭时仍跟踪 sw[2] 档位，
     *   在线打开时不会立刻误触发一次。
     * 只在遥控器控制模式（GIMBAL_RC，auto_mod = 0，add 是增量）生效，避免干扰自动/视觉目标。
     * 注意：本工程没有照搬 Sentinel_gimbal_26 把 sw[1]/sw[2] 从行为模式选择里解耦的做法，
     *       gimbal_behaviour 的模式判断保持原样。好在这里 sw[3] 中位 + sw[1] 下时，
     *       sw[2] 在上或在下都仍判为 GIMBAL_RC，所以拨 sw[2] 不会把云台切走。 */
    sw2 = set_control->gimbal_rc_ctrl->RC.sw[2];
    if (sw2 == RC_SW_UP || sw2 == RC_SW_MID || sw2 == RC_SW_DOWN)
    {
        if (sw2_init == 0)
        {
            /* 第一次读到有效档位只记录，不触发 */
            last_sw2 = sw2;
            sw2_init = 1;
        }
        else if (sw2 != last_sw2)
        {
            if (pitch_step_test_enable && get_behaviour() == GIMBAL_RC)
            {
                /* 本拍 gimbal_absolute_angle_limit 会算出的目标 = absolute_angle_set + add_pitch_angle */
                fp32 pitch_now_set = set_control->gimbal_pitch_j4310.absolute_angle_set + add_pitch_angle;
                /* 软限位余量按本车自身行程 (max_absolute_angle - min_absolute_angle) 的比例算 */
                fp32 pitch_travel = set_control->gimbal_pitch_j4310.max_absolute_angle -
                                    set_control->gimbal_pitch_j4310.min_absolute_angle;
                fp32 pitch_margin = PITCH_SWEEP_MARGIN_RATIO * pitch_travel;
                fp32 pitch_upper = set_control->gimbal_pitch_j4310.max_absolute_angle - pitch_margin;
                fp32 pitch_lower = set_control->gimbal_pitch_j4310.min_absolute_angle + pitch_margin;
                fp32 pitch_next;

                if (pitch_upper > pitch_lower)
                {
                    /* 换向只看"头是否真的到了软限位"：
                     * 一步 π/6 约 30°，而本车总行程只有 0.80 rad（约 46°），
                     * 如果按"目标角"换向，目标会先一步顶到限位、头还在中间时就掉头。 */
                    fp32 pitch_actual = set_control->gimbal_INS_point->Pitch;

                    if (pitch_actual >= pitch_upper - PITCH_SWEEP_ARRIVE_TOL)
                    {
                        pitch_sweep_dir = -1.0f;
                    }
                    else if (pitch_actual <= pitch_lower + PITCH_SWEEP_ARRIVE_TOL)
                    {
                        pitch_sweep_dir = 1.0f;
                    }

                    pitch_next = pitch_now_set + pitch_sweep_dir * PI / 6.0f;

                    /* 到软限位就停住，不在这里反向；反向等头到位后由上面的判断决定 */
                    if (pitch_next > pitch_upper)
                    {
                        pitch_next = pitch_upper;
                    }
                    else if (pitch_next < pitch_lower)
                    {
                        pitch_next = pitch_lower;
                    }

                    add_pitch_angle += pitch_next - pitch_now_set;
                }
            }
            last_sw2 = sw2;
        }
    }

    // yaw电机模式控制
    if (set_control->gimbal_second_yaw_GM6020.gimbal_motor_mode == GIMBAL_MOTOR_RAW)
    {
        // raw模式下，直接发送控制值
        set_control->gimbal_second_yaw_GM6020.raw_cmd_current = add_yaw_angle;
    }
    else if (set_control->gimbal_second_yaw_GM6020.gimbal_motor_mode == GIMBAL_MOTOR_GYRO)
    {
        // gyro模式下，陀螺仪角度控制
#if GIMBAL_YAW_PRBS_ISID_ENABLE
        if (!prbs_isid_active(&g_yaw_id))
        {
            gimbal_absolute_angle_limit(&set_control->gimbal_second_yaw_GM6020, add_yaw_angle);
        }
#else
        gimbal_absolute_angle_limit(&set_control->gimbal_second_yaw_GM6020, add_yaw_angle);
#endif
    }
    else if (set_control->gimbal_second_yaw_GM6020.gimbal_motor_mode == GIMBAL_MOTOR_ENCONDE)
    {
        // enconde模式下，电机编码角度控制
        gimbal_relative_angle_limit(&set_control->gimbal_second_yaw_GM6020, add_yaw_angle);
    }

    // pitch电机模式控制
    if (set_control->gimbal_pitch_j4310.gimbal_motor_mode == GIMBAL_MOTOR_RAW)
    {
        // raw模式下，直接发送控制值
        set_control->gimbal_pitch_j4310.raw_cmd_current = add_pitch_angle;
    }
    else if (set_control->gimbal_pitch_j4310.gimbal_motor_mode == GIMBAL_MOTOR_GYRO)
    {
        // gyro模式下，陀螺仪角度控制
#if GIMBAL_PITCH_PRBS_ISID_ENABLE
        if (!prbs_isid_active(&g_pitch_id))
        {
            gimbal_absolute_angle_limit(&set_control->gimbal_pitch_j4310, add_pitch_angle);
        }
#else
        gimbal_absolute_angle_limit(&set_control->gimbal_pitch_j4310, add_pitch_angle);
#endif
    }
    // else if (set_control->gimbal_pitch_motor.gimbal_motor_mode == GIMBAL_MOTOR_ENCONDE)
    // {
    //     // enconde模式下，电机编码角度控制
    //     gimbal_relative_angle_limit(&set_control->gimbal_pitch_motor, add_pitch_angle);
    // }
}

/**
 * @brief          gimbal control mode :GIMBAL_MOTOR_GYRO, use euler angle calculated by gyro sensor to control.
 * @param[out]     gimbal_motor: yaw motor or pitch motor
 * @retval         none
 */
/**
 * @brief          云台控制模式:GIMBAL_MOTOR_GYRO，使用陀螺仪计算的欧拉角进行控制
 * @param[out]     gimbal_motor:yaw电机或者pitch电机
 * @retval         none
 */
static void gimbal_absolute_angle_limit(gimbal_motor_t* gimbal_motor, fp32 add)
{
    if (gimbal_motor == NULL)
    {
        return;
    }
    if (gimbal_motor == &gimbal_control.gimbal_second_yaw_GM6020)
    {
        if (gimbal_control.auto_mod == 0)
        {
            static fp32 angle_set_yaw, temp_yaw, tmp_delta_angle = 0;

            temp_yaw = gimbal_control.gimbal_INS_point->Yaw;
            angle_set_yaw = gimbal_motor->absolute_angle_set;
            tmp_delta_angle = fmod((angle_set_yaw + add) - (temp_yaw), 2.0f * PI);

            if (tmp_delta_angle > PI)
            {
                tmp_delta_angle -= 2.0f * PI;
            }
            else if (tmp_delta_angle < -PI)
            {
                tmp_delta_angle += 2.0f * PI;
            }
            gimbal_motor->absolute_angle_set = temp_yaw + tmp_delta_angle;
            gimbal_motor->GM6020.Feedforward_Omega = 0;
            gimbal_motor->GM6020.Feedforward_Current = 0;
            if (gimbal_motor->absolute_angle >= gimbal_motor->max_absolute_angle)
            {
                gimbal_motor->absolute_angle_set = gimbal_motor->max_absolute_angle - 0.01f;
            }
            if (gimbal_motor->absolute_angle < gimbal_motor->min_absolute_angle)
            {
                gimbal_motor->absolute_angle_set = gimbal_motor->min_absolute_angle + 0.01f;
            }
        }
        else if (gimbal_control.auto_mod == 1)
        {
            static fp32 angle_set_yaw, temp_yaw, tmp_delta_angle = 0;

            temp_yaw = gimbal_control.gimbal_INS_point->Yaw;
            angle_set_yaw = gimbal_motor->absolute_angle_set;
            tmp_delta_angle = fmod((add) - (temp_yaw), 2.0f * PI);

            if (tmp_delta_angle > PI)
            {
                tmp_delta_angle -= 2.0f * PI;
            }
            else if (tmp_delta_angle < -PI)
            {
                tmp_delta_angle += 2.0f * PI;
            }
            gimbal_motor->absolute_angle_set = temp_yaw + tmp_delta_angle;
            gimbal_motor->GM6020.Feedforward_Omega = gimbal_control.gimbal_vision_point->gimbal_yaw_vel;
            gimbal_motor->GM6020.Feedforward_Current = 0.0f;//gimbal_control.gimbal_vision_point->gimbal_yaw_acc * 0.041f;
            if (gimbal_motor->absolute_angle >= gimbal_motor->max_absolute_angle)
            {
                gimbal_motor->absolute_angle_set = gimbal_motor->max_absolute_angle;
            }
            if (gimbal_motor->absolute_angle < gimbal_motor->min_absolute_angle)
            {
                gimbal_motor->absolute_angle_set = gimbal_motor->min_absolute_angle;
            }
        }
    }
    else if (gimbal_motor == &gimbal_control.gimbal_pitch_j4310)
    {
        if (gimbal_control.auto_mod == 0)
        {
            static fp32 angle_set = 0;
            angle_set = gimbal_motor->absolute_angle_set;
            gimbal_motor->absolute_angle_set = angle_set + add;
            gimbal_motor->dm_gimbal_motor.Feedforward_Omega = 0;
            gimbal_motor->dm_gimbal_motor.Feedforward_Torque = 0;
            if (gimbal_motor->absolute_angle_set > gimbal_motor->max_absolute_angle)
            {
                gimbal_motor->absolute_angle_set = gimbal_motor->max_absolute_angle;
            }
            if (gimbal_motor->absolute_angle_set < gimbal_motor->min_absolute_angle)
            {
                gimbal_motor->absolute_angle_set = gimbal_motor->min_absolute_angle;
            }
        }
        else
        {
            gimbal_motor->absolute_angle_set = add;
            gimbal_motor->dm_gimbal_motor.Feedforward_Omega = gimbal_control.gimbal_vision_point->gimbal_pitch_vel;
            gimbal_motor->dm_gimbal_motor.Feedforward_Torque = 0;//gimbal_control.gimbal_vision_point->gimbal_pitch_acc;

            if (gimbal_motor->absolute_angle_set > gimbal_motor->max_absolute_angle)
            {
                gimbal_motor->absolute_angle_set = gimbal_motor->max_absolute_angle;
            }
            if (gimbal_motor->absolute_angle_set < gimbal_motor->min_absolute_angle)
            {
                gimbal_motor->absolute_angle_set = gimbal_motor->min_absolute_angle;
            }
        }

        // // 当前误差角度
        // static fp32 error_angle = 0;
        // static fp32 angle_set = 0;
        // error_angle = rad_format(gimbal_motor->absolute_angle_set - gimbal_motor->absolute_angle);
        // // 云台相对角度+ 误差角度 + 新增角度 如果大于 最大机械角度
        // if (gimbal_motor->relative_angle + error_angle + add > gimbal_motor->max_relative_angle)
        // {
        //     // 如果是往最大机械角度控制方向
        //     if (add < 0.0f)
        //     {
        //         // 计算出一个最大的添加角度，
        //         add = gimbal_motor->max_relative_angle - gimbal_motor->relative_angle - error_angle;
        //     }
        // }
        // else if (gimbal_motor->relative_angle + error_angle + add < gimbal_motor->min_relative_angle)
        // {
        //     if (add > 0.0f)
        //     {
        //         add = gimbal_motor->min_relative_angle - gimbal_motor->relative_angle - error_angle;
        //     }
        // }
        // angle_set = gimbal_motor->absolute_angle_set;
        // gimbal_motor->absolute_angle_set = rad_format(angle_set + add);
    }
}

/**
 * @brief          gimbal control mode :GIMBAL_MOTOR_ENCONDE, use the encode relative angle  to control.
 * @param[out]     gimbal_motor: yaw motor or pitch motor
 * @retval         none
 */
/**
 * @brief          云台控制模式:GIMBAL_MOTOR_ENCONDE，使用编码相对角进行控制
 * @param[out]     gimbal_motor:yaw电机或者pitch电机
 * @retval         none
 */
static void gimbal_relative_angle_limit(gimbal_motor_t* gimbal_motor, fp32 add)
{
    if (gimbal_motor == NULL)
    {
        return;
    }

    // gimbal_motor->relative_angle_set += add;

    if (gimbal_motor == &gimbal_control.gimbal_second_yaw_GM6020)
    {
        gimbal_motor->relative_angle_set = 0;
        // 云台yaw轴相对角度限制
        // if (gimbal_motor->relative_angle_set < 0)
        // {
        //     gimbal_motor->relative_angle_set = 2 * PI + gimbal_motor->relative_angle_set;
        // }
        // else if (gimbal_motor->relative_angle_set > 2 * PI)
        // {
        //     gimbal_motor->relative_angle_set = gimbal_motor->relative_angle_set - 2 * PI;
        // }

    }
    else if (gimbal_motor == &gimbal_control.gimbal_pitch_j4310)
    {
        // 云台pitch轴相对角度限制，防止pitch轴转动过度
        // if (gimbal_motor->relative_angle_set >= motor_ecd_to_angle_change(
        //     GIMBAL_PITCH_MAX_ENCODE, gimbal_motor->offset_ecd))
        // {
        //     gimbal_motor->relative_angle_set = motor_ecd_to_angle_change(
        //         GIMBAL_PITCH_MAX_ENCODE, gimbal_motor->offset_ecd);
        // }
        // else if (gimbal_motor->relative_angle_set <= motor_ecd_to_angle_change(
        //     GIMBAL_PITCH_MIN_ENCODE, gimbal_motor->offset_ecd))
        // {
        //     gimbal_motor->relative_angle_set = motor_ecd_to_angle_change(
        //         GIMBAL_PITCH_MIN_ENCODE, gimbal_motor->offset_ecd);
        // }
    }
}

/**
 * @brief          控制循环，根据控制设定值，计算电机电流值，进行控制
 * @param[out]     gimbal_control_loop:"gimbal_control"变量指针.
 * @retval         none
 */
static void gimbal_control_loop(gimbal_control_t* control_loop)
{
    if (control_loop == NULL)
    {
        return;
    }
    //Yaw
    if (control_loop->gimbal_second_yaw_GM6020.gimbal_motor_mode == GIMBAL_MOTOR_INIT)
    {
        gimbal_motor_init_angle_control(&control_loop->gimbal_second_yaw_GM6020);
    }
    else if (control_loop->gimbal_second_yaw_GM6020.gimbal_motor_mode == GIMBAL_MOTOR_RAW)
    {
        gimbal_motor_raw_angle_control(&control_loop->gimbal_second_yaw_GM6020);
    }
    else if (control_loop->gimbal_second_yaw_GM6020.gimbal_motor_mode == GIMBAL_MOTOR_GYRO)
    {
        gimbal_motor_absolute_angle_control(&control_loop->gimbal_second_yaw_GM6020);
    }
    else if (control_loop->gimbal_second_yaw_GM6020.gimbal_motor_mode == GIMBAL_MOTOR_ENCONDE)
    {
        gimbal_motor_relative_angle_control(&control_loop->gimbal_second_yaw_GM6020);
    }
    //Pitch
    if (control_loop->gimbal_pitch_j4310.gimbal_motor_mode == GIMBAL_MOTOR_INIT)
    {
        gimbal_motor_init_angle_control(&control_loop->gimbal_pitch_j4310);
    }
    else if (control_loop->gimbal_pitch_j4310.gimbal_motor_mode == GIMBAL_MOTOR_RAW)
    {
        gimbal_motor_raw_angle_control(&control_loop->gimbal_pitch_j4310);
    }
    else if (control_loop->gimbal_pitch_j4310.gimbal_motor_mode == GIMBAL_MOTOR_GYRO)
    {
        gimbal_motor_absolute_angle_control(&control_loop->gimbal_pitch_j4310);
    }
    else if (control_loop->gimbal_pitch_j4310.gimbal_motor_mode == GIMBAL_MOTOR_ENCONDE)
    {
        gimbal_motor_relative_angle_control(&control_loop->gimbal_pitch_j4310);
    }
}

/**
 * @brief          云台控制模式:GIMBAL_MOTOR_INIT
 * @param[out]     gimbal_motor:yaw电机或者pitch电机
 * @retval         none
 */
static void gimbal_motor_init_angle_control(gimbal_motor_t* gimbal_motor)
{
    if (gimbal_motor == &gimbal_control.gimbal_second_yaw_GM6020)
    {
#if GIMBAL_YAW_PRBS_ISID_ENABLE
        prbs_isid_abort(&g_yaw_id);
#endif
        Motor_GM6020_Output(&gimbal_motor->GM6020);
        // Motor_DM_1_To_4_TIM_1ms_Calculate_PeriodElapsedCallback(&gimbal_motor->dm_gimbal_1_To_4motor);
    }
    else if (gimbal_motor == &gimbal_control.gimbal_pitch_j4310)
    {
#if GIMBAL_PITCH_PRBS_ISID_ENABLE
        prbs_isid_abort(&g_pitch_id);
#endif
        gimbal_control.gimbal_pitch_j4310.dm_gimbal_motor.Control_Torque = 0.0f;
        // Motor_DM_Normal_TIM_Send_PeriodElapsedCallback(&gimbal_motor->dm_gimbal_motor);
    }
}


/**
 * @brief          云台控制模式:GIMBAL_MOTOR_GYRO，使用陀螺仪计算的欧拉角进行控制
 * @param[out]     gimbal_motor:yaw电机或者pitch电机
 * @retval         none
 */

static void gimbal_motor_absolute_angle_control(gimbal_motor_t* gimbal_motor)
{
    if (gimbal_motor == NULL)
    {
        return;
    }
    if (gimbal_motor == &gimbal_control.gimbal_second_yaw_GM6020)
     {
        fp32 yaw_err;
        fp32 i_cmd;
        fp32 dt_s = (gimbal_motor->dt > 0.0f && gimbal_motor->dt < 0.01f) ? gimbal_motor->dt : 0.001f;
        fp32 y_i_lim = (g_yaw_i_max > 0.0f && g_yaw_i_max <= 1.5f) ? g_yaw_i_max : 0.3f;

        yaw_err = Math_Modulus_Normalization(
            gimbal_motor->absolute_angle_set - gimbal_control.gimbal_INS_point->Yaw, 2.0f * PI);

        if (g_yaw_ki > 0.0f)
        {
            fp32 tmp_i = g_yaw_integral + g_yaw_ki * yaw_err * dt_s;
            Math_Constrain(&tmp_i, -y_i_lim, y_i_lim);
            g_yaw_integral = tmp_i;
        }
        else
        {
            g_yaw_integral = 0.0f;
        }

        i_cmd = g_yaw_k1 * yaw_err
              + g_yaw_k2 * (g_yaw_ff_scale * gimbal_motor->GM6020.Feedforward_Omega
                              - gimbal_control.gimbal_INS_point->Gyro[2])
              + g_yaw_integral;

#if GIMBAL_YAW_PRBS_ISID_ENABLE
        if (g_yaw_id.enable == 0U && !prbs_isid_active(&g_yaw_id))
        {
            i_cmd -= gimbal_motor->disturbance_prediction * gimbal_motor->I / YAW_KT;
        }
        Math_Constrain(&i_cmd, -YAW_LQR_I_MAX, YAW_LQR_I_MAX);

        {
            fp32 tau_lqr = i_cmd * YAW_KT;
            fp32 yaw_deg = gimbal_control.gimbal_INS_point->Yaw * GIMBAL_RAD_TO_DEG_F;
            fp32 yaw_enc_deg = gimbal_motor->GM6020.Rx_Data.Now_Angle * GIMBAL_RAD_TO_DEG_F;
            fp32 tau_cmd = prbs_isid_apply(&g_yaw_id, tau_lqr, yaw_deg, 0.0f);
            fp32 i_final = tau_cmd / YAW_KT;
            Math_Constrain(&i_final, -YAW_LQR_I_MAX, YAW_LQR_I_MAX);
            int16_t raw_cmd = (int16_t)(i_final * GM6020_Current_To_Out);
            fp32 actual_torque_nm = (fp32)raw_cmd / GM6020_Current_To_Out * YAW_KT;

            gimbal_motor->GM6020.Out = (fp32)raw_cmd;
            prbs_isid_update(&g_yaw_id, actual_torque_nm,
                             gimbal_control.gimbal_INS_point->Gyro[2],
                             yaw_enc_deg, gimbal_motor->dt);
        }
#else
        /* 保留 LQR 形式，不加 LESO 补偿 */
        Math_Constrain(&i_cmd, -YAW_LQR_I_MAX, YAW_LQR_I_MAX);
        gimbal_motor->GM6020.Out = i_cmd * GM6020_Current_To_Out;  /* A -> CAN 指令 */
#endif
         Motor_GM6020_Output(&gimbal_motor->GM6020);
        // gimbal_motor->GM6020.Target_Angle = gimbal_motor->absolute_angle_set;
        // Motor_GM6020_TIM_Calculate_PeriodElapsedCallback(&gimbal_motor->GM6020);
    }
    else if (gimbal_motor == &gimbal_control.gimbal_pitch_j4310)
    {
          //smc.ref = gimbal_motor->absolute_angle_set;
          //SMC_Pitch_Tick(&smc,gimbal_control.gimbal_INS_point->Pitch,-gimbal_control.gimbal_INS_point->Gyro[1]);
        // gimbal_motor->PID_Angle.Target = gimbal_motor->absolute_angle_set;
        // gimbal_motor->PID_Angle.Now = gimbal_control.gimbal_INS_point->Pitch;
        // PID_TIM_Adjust_PeriodElapsedCallback(&gimbal_motor->PID_Angle);
        //
        // gimbal_motor->PID_Omega.Target = gimbal_motor->PID_Angle.Out + gimbal_motor->dm_gimbal_motor.Feedforward_Omega;
        // gimbal_motor->PID_Omega.Now = -gimbal_control.gimbal_INS_point->Gyro[1];
        // PID_TIM_Adjust_PeriodElapsedCallback(&gimbal_motor->PID_Omega);
        // gimbal_motor->dm_gimbal_motor.Control_Torque = gimbal_motor->PID_Omega.Out+ gimbal_motor->dm_gimbal_motor.Feedforward_Omega;
        // gimbal_control.gimbal_pitch_j4310.dm_gimbal_motor.Control_Torque = -(0.559f * arm_cos_f32(INS.Pitch) + 0 * INS.Gyro[1]);
        //  //LQR+ESO
        //    fp32 k1,k2;
        //    k1 = 40.9443f;
        //    k2 = 1.5f;
        //    gimbal_motor->dm_gimbal_motor.Control_Torque = k1 * (gimbal_motor->absolute_angle_set - gimbal_motor->absolute_angle) + k2 * (gimbal_motor->dm_gimbal_motor.Feedforward_Omega + gimbal_control.gimbal_INS_point->Gyro[1]);
         //  gimbal_motor->dm_gimbal_motor.Control_Torque -= (0.4323f * arm_cos_f32(INS.Pitch) + 0.03448f * INS.Gyro[1]);
         // gimbal_motor->dm_gimbal_motor.Control_Torque -= gimbal_motor->disturbance_prediction * gimbal_motor->I;

        {
            fp32 pitch_rad = gimbal_control.gimbal_INS_point->Pitch;
            fp32 pitch_gyro = -gimbal_control.gimbal_INS_point->Gyro[1];
            fp32 pitch_err = gimbal_motor->absolute_angle_set - pitch_rad;
            fp32 pitch_gyro_err = g_pitch_ff_scale * gimbal_motor->dm_gimbal_motor.Feedforward_Omega - pitch_gyro;
            fp32 gravity_nm = g_pitch_g_cos * arm_cos_f32(pitch_rad);
            fp32 dt_s = (gimbal_motor->dt > 0.0f && gimbal_motor->dt < 0.01f) ? gimbal_motor->dt : 0.001f;
            fp32 p_i_lim = (g_pitch_i_max > 0.0f && g_pitch_i_max <= 1.5f) ? g_pitch_i_max : 0.5f;
            fp32 p_u_lim = (g_pitch_u_max > 0.0f && g_pitch_u_max <= 5.0f) ? g_pitch_u_max : 3.0f;

            /* 积分项（组成 PID 形式的 LQR，带抗饱和限幅） */
            pitch_lqr_integral += g_pitch_ki * pitch_err * dt_s;
            Math_Constrain(&pitch_lqr_integral, -p_i_lim, p_i_lim);

            /* 保留 LQR 形式 (k1*e + k2*e_dot) + I + 带角度重力补偿，不加 LESO */
            fp32 tau_cmd = g_pitch_k1 * pitch_err
                         + g_pitch_k2 * pitch_gyro_err
                         + pitch_lqr_integral
                         + gravity_nm
                         + g_pitch_acc_ff * gimbal_control.gimbal_vision_point->gimbal_pitch_acc;
            Math_Constrain(&tau_cmd, -p_u_lim, p_u_lim);

            gimbal_motor->dm_gimbal_motor.Control_Torque = tau_cmd;
        }
    }
}

static void gimbal_output_to_motor(gimbal_control_t *gimbal)
{
    if (gimbal == NULL)
    {
        return;
    }

    Motor_DM_Normal_TIM_Send_PeriodElapsedCallback(&gimbal->gimbal_pitch_j4310.dm_gimbal_motor);
}

/**
 * @brief          云台控制模式:GIMBAL_MOTOR_ENCONDE，使用编码相对角进行控制
 * @param[out]     gimbal_motor:yaw电机或者pitch电机
 * @retval         none
 */
static void gimbal_motor_relative_angle_control(gimbal_motor_t* gimbal_motor)
{
    if (gimbal_motor == NULL)
    {
        return;
    }
#if GIMBAL_YAW_PRBS_ISID_ENABLE
    if (gimbal_motor == &gimbal_control.gimbal_second_yaw_GM6020)
    {
        prbs_isid_abort(&g_yaw_id);
    }
#endif
    //计算云台电机控制电流
    gimbal_motor->PID_Relative_Angle.Target = gimbal_motor->relative_angle_set;
    gimbal_motor->PID_Relative_Angle.Now = gimbal_motor->relative_angle;
    PID_TIM_Adjust_PeriodElapsedCallback(&gimbal_motor->PID_Relative_Angle);

    gimbal_motor->PID_Relative_Omega.Target = gimbal_motor->PID_Relative_Angle.Out;
    gimbal_motor->PID_Relative_Omega.Now = gimbal_control.gimbal_second_yaw_GM6020.GM6020.Rx_Data.Now_Omega;
    PID_TIM_Adjust_PeriodElapsedCallback(&gimbal_motor->PID_Relative_Omega);

    gimbal_motor->GM6020.Out = gimbal_motor->PID_Relative_Omega.Out * GM6020_Voltage_To_Out;
    Motor_GM6020_Output(&gimbal_motor->GM6020);
}

/**
 * @brief          云台控制模式:GIMBAL_MOTOR_RAW，电流值直接发送到CAN总线.
 * @param[out]     gimbal_motor:yaw电机或者pitch电机
 * @retval         none
 */
static void gimbal_motor_raw_angle_control(gimbal_motor_t* gimbal_motor)
{
    if (gimbal_motor == NULL)
    {
        return;
    }
    gimbal_motor->GM6020.Out = 0.0f;
    gimbal_motor->dm_gimbal_1_To_4motor.Out = 0.0f;
    if (gimbal_motor == &gimbal_control.gimbal_second_yaw_GM6020)
    {
#if GIMBAL_YAW_PRBS_ISID_ENABLE
        prbs_isid_abort(&g_yaw_id);
#endif
        Motor_GM6020_Output(&gimbal_motor->GM6020);
    }
    else if (gimbal_motor == &gimbal_control.gimbal_pitch_j4310)
    {
#if GIMBAL_PITCH_PRBS_ISID_ENABLE
        prbs_isid_abort(&g_pitch_id);
#endif
        gimbal_motor->dm_gimbal_motor.Control_Torque = 0.0f;
    }
}


/**
 * @brief 云台二阶线性控制器初始化
 *
 * @param controller 云台二阶线性控制器结构体
 * @param k_feed_forward 前馈系数
 * @param k_angle_error 角度误差系数
 * @param k_angle_speed 角速度系数
 * @param max_out 最大输出值
 * @param min_out 最小输出值
 */
static void gimbal_motor_second_order_linear_controller_init(gimbal_motor_second_order_linear_controller_t* controller,
                                                             fp32 k_feed_forward, fp32 k_angle_error,
                                                             fp32 k_angle_speed, fp32 max_out, fp32 min_out)
{
    // 前馈项系数
    controller->k_feed_forward = k_feed_forward;
    // 反馈矩阵系数
    controller->k_angle_error = k_angle_error;
    controller->k_angle_speed = k_angle_speed;
    // 设置最大输出值
    controller->max_out = max_out;
    // 设置最小输出值
    controller->min_out = min_out;
}

/**
 * @brief 云台二阶线性控制器计算
 *
 * @param controller 云台二阶线性控制器结构体
 * @param set_angle 角度设置值
 * @param cur_angle 当前角度
 * @param cur_angle_speed 当前角速度
 * @param cur_current 当前电流
 * @return 返回系统输入
 */
static fp32 gimbal_motor_second_order_linear_controller_calc(gimbal_motor_second_order_linear_controller_t* controller,
                                                             fp32 set_angle, fp32 cur_angle, fp32 cur_angle_speed,
                                                             fp32 cur_current)
{
    // 赋值
    controller->cur_angle = cur_angle;
    controller->set_angle = set_angle;
    controller->cur_angle_speed = cur_angle_speed;
    // 将当前电流值乘以一个小于1的系数当作阻挡系统固有扰动的前馈项
    controller->feed_forward = controller->k_feed_forward * cur_current;
    // 计算误差 = 设定角度 - 当前角度
    controller->angle_error = controller->set_angle - controller->cur_angle;
    // 将误差值限制 -PI ~ PI 之间
    controller->angle_error = rad_format(controller->angle_error);
    // 计算输出值 = 前馈值 + 角度误差值 * 系数 + 角速度 * 系数
    controller->output = controller->feed_forward + controller->angle_error * controller->k_angle_error + (-controller->
        cur_angle_speed * controller->k_angle_speed);

    //限制输出值，防止出现电机崩溃的情况
    if (controller->output >= controller->max_out)
    {
        controller->output = controller->max_out;
    }
    else if (controller->output <= controller->min_out)
    {
        controller->output = controller->min_out;
    }

    return controller->output;
}

//获取场地正方向
fp32 get_yaw_positive_direction(void)
{
    return gimbal_control.yaw_positive_direction;
}

// 平滑过渡函数
void smooth_transition(float* current_value, float target_value, float smoothing_factor)
{
    // 平滑因子应该在0和1之间，越接近1，过渡越快
    *current_value += (target_value - *current_value) * smoothing_factor;
}

void gimbal_keep_alive(gimbal_control_t* keep_alive)
{
    static uint32_t Counter_KeepAlive = 0;
    if (Counter_KeepAlive++ > 100)
    {
        Counter_KeepAlive = 0;

        // if (keep_alive->gimbal_pitch_j4310.gimbal_motor_mode == GIMBAL_MOTOR_RAW)
        // {
        //     Motor_DM_Normal_CAN_Send_Disable(&keep_alive->gimbal_pitch_j4310.dm_gimbal_motor);
        // }
        // else
        // {
        //     Motor_DM_Normal_CAN_Send_Enable(&keep_alive->gimbal_pitch_j4310.dm_gimbal_motor);
        // }
        //
        Motor_DM_Normal_TIM_Alive_PeriodElapsedCallback(&keep_alive->gimbal_pitch_j4310.dm_gimbal_motor);
        // Motor_DM_1_To_4_TIM_100ms_Alive_PeriodElapsedCallback(&keep_alive->gimbal_pitch_j4310.dm_gimbal_1_To_4motor);
        //
        // Motor_DM_1_To_4_TIM_100ms_Alive_PeriodElapsedCallback(
        //     &keep_alive->gimbal_second_yaw_j4310.dm_gimbal_1_To_4motor);
    }

    if (keep_alive->gimbal_pitch_j4310.dm_gimbal_motor.Motor_DM_Status != Motor_DM_Status_ENABLE)
    {
        Motor_Status[0] = 0;
    }
    else
    {
        Motor_Status[0] = 1;
    }

    if (keep_alive->gimbal_second_yaw_GM6020.dm_gimbal_1_To_4motor.Motor_DM_Status != Motor_DM_Status_ENABLE)
    {
        Motor_Status[2] = 0;
    }
    else
    {
        Motor_Status[2] = 1;
    }
}

void FSM_TIM_Calculate_PeriodElapsedCallback_Avoid(FSM_t* FSM)
{
    FSM->Status[FSM->Now_Status].Count_Time++;

    // 自己接着编写状态转移函数
    switch (FSM->Now_Status)
    {
        case Normal:
            {
                if (fabsf(gimbal_control.gimbal_second_yaw_GM6020.dm_gimbal_1_To_4motor.Rx_Data.Now_Current) > 10.0f)
                {
                    FSM_Set_Status(FSM, Suspect);
                }
                break;
            }
        case Suspect:
            {
                static int mod = 0;
                mod++;

                if (mod > 50)
                {
                    FSM_Set_Status(FSM, Confirm);
                    mod = 0;
                }
                break;
            }
        case Confirm:
            {
                FSM_Set_Status(FSM, Progress);
                break;
            }
        case Progress:
            {
                gimbal_control.gimbal_second_yaw_GM6020.dm_gimbal_1_To_4motor.Out = 0;
                Motor_DM_1_To_4_Output(&gimbal_control.gimbal_second_yaw_GM6020.dm_gimbal_1_To_4motor);

                static int mod = 0;
                mod++;

                if (mod > 2000 && gimbal_control.gimbal_second_yaw_GM6020.dm_gimbal_1_To_4motor.Rx_Data.Now_Current <
                    1.0f)
                {
                    gimbal_control.gimbal_second_yaw_GM6020.dm_gimbal_1_To_4motor.Target_Angle = gimbal_control.
                        gimbal_INS_point->Yaw;
                    FSM_Set_Status(FSM, Normal);
                    mod = 0;
                }
                break;
            }
    }
}

void FSM_TIM_Calculate_PeriodElapsedCallback_Avoid_Pitch(FSM_t* FSM)
{
    FSM->Status[FSM->Now_Status].Count_Time++;

    // 自己接着编写状态转移函数
    switch (FSM->Now_Status)
    {
        case Normal:
            {
                if (fabsf(gimbal_control.gimbal_pitch_j4310.dm_gimbal_1_To_4motor.Rx_Data.Now_Current) > 10.0f)
                {
                    FSM_Set_Status(FSM, Suspect);
                }
                break;
            }
        case Suspect:
            {
                static int mod = 0;
                mod++;

                if (mod > 60)
                {
                    FSM_Set_Status(FSM, Confirm);
                    mod = 0;
                }
                break;
            }
        case Confirm:
            {
                FSM_Set_Status(FSM, Progress);
                break;
            }
        case Progress:
            {
                gimbal_control.gimbal_pitch_j4310.dm_gimbal_1_To_4motor.Out = 0;
                Motor_DM_1_To_4_Output(&gimbal_control.gimbal_pitch_j4310.dm_gimbal_1_To_4motor);

                static int mod = 0;
                mod++;

                if (mod > 2000 && gimbal_control.gimbal_pitch_j4310.dm_gimbal_1_To_4motor.Rx_Data.Now_Current < 1.0f)
                {
                    gimbal_control.gimbal_pitch_j4310.dm_gimbal_1_To_4motor.Target_Angle = gimbal_control.
                        gimbal_INS_point->Pitch;
                    FSM_Set_Status(FSM, Normal);
                    mod = 0;
                }
                break;
            }
    }
}
