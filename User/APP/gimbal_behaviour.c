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
  *
  @verbatim
  ==============================================================================
        
    如果要添加一个新的行为模式
    1.首先，在gimbal_behaviour.h文件中， 添加一个新行为名字在 gimbal_behaviour_e
    erum
    {  
        ...
        ...
        GIMBAL_XXX_XXX, // 新添加的
    }gimbal_behaviour_e,

    2. 实现一个新的函数 gimbal_xxx_xxx_control(fp32 *yaw, fp32 *pitch, gimbal_control_t *gimbal_control_set);
        "yaw, pitch" 参数是云台运动控制输入量
        第一个参数: 'yaw' 通常控制yaw轴移动,通常是角度增量,正值是逆时针运动,负值是顺时针
        第二个参数: 'pitch' 通常控制pitch轴移动,通常是角度增量,正值是逆时针运动,负值是顺时针
        在这个新的函数, 你能给 "yaw"和"pitch"赋值想要的参数
    3.  在"gimbal_behavour_set"这个函数中，添加新的逻辑判断，给gimbal_behaviour赋值成GIMBAL_XXX_XXX
        在gimbal_behaviour_mode_set函数最后，添加"else if(gimbal_behaviour == GIMBAL_XXX_XXX)" ,然后选择一种云台控制模式
        3种:
        GIMBAL_MOTOR_RAW : 使用'yaw' and 'pitch' 作为电机电流设定值,直接发送到CAN总线上.
        GIMBAL_MOTOR_ENCONDE : 'yaw' and 'pitch' 是角度增量,  控制编码相对角度.
        GIMBAL_MOTOR_GYRO : 'yaw' and 'pitch' 是角度增量,  控制陀螺仪绝对角度.
    4.  在"gimbal_behaviour_control_set" 函数的最后，添加
        else if(gimbal_behaviour == GIMBAL_XXX_XXX)
        {
            gimbal_xxx_xxx_control(&rc_add_yaw, &rc_add_pit, gimbal_control_set);
        }
  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */

#include "gimbal_behaviour.h"
#include "arm_math.h"
//#include "bsp_buzzer.h"
//#include "detect_task.h"
#include <sys/types.h>

#include "user_lib.h"
#include "bsp_usart.h"
#include "chassis_task.h"

int scanflag = 0;

extern radar_txfifo_t radar_txfifo;
extern chassis_move_t* chassis_move_mode;

/**
  * @brief          通过判断角速度来判断云台是否到达极限位置
  */
#define gimbal_cali_gyro_judge(gyro, cmd_time, angle_set, angle, ecd_set, ecd, step) \
    {                                                                                \
        if ((gyro) < GIMBAL_CALI_GYRO_LIMIT)                                         \
        {                                                                            \
            (cmd_time)++;                                                            \
            if ((cmd_time) > GIMBAL_CALI_STEP_TIME)                                  \
            {                                                                        \
                (cmd_time) = 0;                                                      \
                (angle_set) = (angle);                                               \
                (ecd_set) = (ecd);                                                   \
                (step)++;                                                            \
            }                                                                        \
        }                                                                            \
    }


/**
  * @brief          云台行为状态机设置.
  * @param[in]      gimbal_mode_set: 云台数据指针
  * @retval         none
  */
static void gimbal_behavour_set(gimbal_control_t* gimbal_mode_set);

/**
  * @brief          当云台行为模式是GIMBAL_ZERO_FORCE, 这个函数会被调用,云台控制模式是raw模式.原始模式意味着
  *                 设定值会直接发送到CAN总线上,这个函数将会设置所有为0.
  */
static void gimbal_zero_force_control(fp32* yaw, fp32* pitch, gimbal_control_t* gimbal_control_set);

/**
  * @brief          云台初始化控制，电机是陀螺仪角度控制，云台先抬起pitch轴，后旋转yaw轴
  */
// static void gimbal_init_control(fp32 *yaw, fp32 *pitch, gimbal_control_t *gimbal_control_set);

/**
  * @brief          云台控制，电机是角度控制，
  * @param[out]     yaw: yaw轴角度控制，为角度的增量 单位 rad
           * @param[out]     pitch:pitch轴角度控制，为角度的增量 单位 rad
  * @param[in]      gimbal_control_set:云台数据指针
  */
static void gimbal_RC_control(fp32* yaw, fp32* pitch, gimbal_control_t* gimbal_control_set);

/**
  * @brief          云台进入遥控器无输入控制，电机是相对角度控制，
  * @author         RM
  */
static void gimbal_motionless_control(fp32* yaw, fp32* pitch, gimbal_control_t* gimbal_control_set);
static void gimbal_through_control(fp32* yaw, fp32* pitch, gimbal_control_t* gimbal_control_set);
/**
 * @brief                     云台进入自动模式，云台姿态受视觉上位机控制，电机是绝对角度控制
 *
 * @param yaw                 yaw轴角度增量
 * @param pitch               pitch轴角度增量
 * @param gimbal_control_set  云台数据指针
 * @author                    yuanluochen
 */
static void gimbal_auto_attack_control(fp32* yaw, fp32* pitch, gimbal_control_t* gimbal_control_set);

static void gimbal_auto_attack_back_control(fp32* yaw, fp32* pitch, gimbal_control_t* gimbal_control_set);

/**
 * @brief                     云台进入自动扫描模式，云台yaw轴pitch轴浮动扫描
 *
 * @param yaw                 yaw 轴角度增量
 * @param pitch               pitch 轴角度增量
 * @param gimbal_control_set  云台指针
 */
static void gimbal_auto_scan_control(fp32* yaw, fp32* pitch, gimbal_control_t* gimbal_control_set);

/**
 * @brief                     云台进入自动移动模式，云台姿态受命令，电机是绝对角度控制
 *
 * @param yaw                 yaw 轴角度增量
 * @param pitch               pitch 轴角度增量
 * @param gimbal_control_set  云台指针
 */
static void gimbal_auto_move_control(fp32* yaw, fp32* pitch, gimbal_control_t* gimbal_control_set);


/*----------------------------------结构体---------------------------*/
//云台行为状态机
static gimbal_behaviour_e gimbal_behaviour = GIMBAL_ZERO_FORCE;
static gimbal_behaviour_e last_gimbal_behaviour = GIMBAL_ZERO_FORCE;
/*----------------------------------内部变量---------------------------*/
int yaw_flag = 0;
fp32 Pitch_Set[8] = {0};
/*----------------------------------外部变量---------------------------*/
//云台初始化完毕标志位
bool_t gimbal_init_finish_flag = 0;
extern vision_rxfifo_t vision_rxfifo;
extern vision_rxfifo_t* vision_rx;


/**
  * @brief          gimbal_set_mode函数调用在gimbal_task.c,云台行为状态机以及电机状态机设置
  * @param[out]     gimbal_mode_set: 云台数据指针
  * @retval         none
  */

void gimbal_behaviour_mode_set(gimbal_control_t* gimbal_mode_set)
{
    if (gimbal_mode_set == NULL)
    {
        return;
    }
    //set gimbal_behaviour variable
    //云台行为状态机设置
    gimbal_behavour_set(gimbal_mode_set);
    //accoring to gimbal_behaviour, set motor control mode
    //根据云台行为状态机设置电机状态机
    if (gimbal_behaviour == GIMBAL_ZERO_FORCE)
    {
        // 无力模式下,设置为电机原始值控制，方便让电机处于无力态
        gimbal_mode_set->gimbal_second_yaw_GM6020.gimbal_motor_mode = GIMBAL_MOTOR_RAW;
        gimbal_mode_set->gimbal_pitch_j4310.gimbal_motor_mode = GIMBAL_MOTOR_RAW;
    }
    else if (gimbal_behaviour == GIMBAL_RC)
    {
        gimbal_mode_set->gimbal_second_yaw_GM6020.gimbal_motor_mode = GIMBAL_MOTOR_GYRO; // yaw轴通过陀螺仪的绝对角控制
        gimbal_mode_set->gimbal_pitch_j4310.gimbal_motor_mode = GIMBAL_MOTOR_GYRO; // pitch轴通过陀螺仪的绝对角控制
    }
    else if (gimbal_behaviour == GIMBAL_INIT)
    {
        gimbal_mode_set->gimbal_second_yaw_GM6020.gimbal_motor_mode = GIMBAL_MOTOR_GYRO; // yaw轴通过陀螺仪的绝对角控制
        gimbal_mode_set->gimbal_pitch_j4310.gimbal_motor_mode = GIMBAL_MOTOR_GYRO; // pitch轴通过陀螺仪的绝对角控制
    }
    else if (gimbal_behaviour == GIMBAL_AUTO_SCAN)
    {
        gimbal_mode_set->gimbal_second_yaw_GM6020.gimbal_motor_mode = GIMBAL_MOTOR_GYRO; // yaw轴通过陀螺仪的绝对角控制
        gimbal_mode_set->gimbal_pitch_j4310.gimbal_motor_mode = GIMBAL_MOTOR_GYRO; // pitch轴通过陀螺仪的绝对角控制
    }
    else if (gimbal_behaviour == GIMBAL_AUTO_ATTACK)
    {
        gimbal_mode_set->gimbal_second_yaw_GM6020.gimbal_motor_mode = GIMBAL_MOTOR_GYRO; // yaw轴通过陀螺仪的绝对角控制
        gimbal_mode_set->gimbal_pitch_j4310.gimbal_motor_mode = GIMBAL_MOTOR_GYRO; // pitch轴通过陀螺仪的绝对角控制
    }
    else if (gimbal_behaviour == GIMBAL_AUTO_BACK)
    {
        gimbal_mode_set->gimbal_second_yaw_GM6020.gimbal_motor_mode = GIMBAL_MOTOR_ENCONDE; // yaw轴通过陀螺仪的绝对角控制
        gimbal_mode_set->gimbal_pitch_j4310.gimbal_motor_mode = GIMBAL_MOTOR_GYRO; // pitch轴通过陀螺仪的绝对角控制
    }
    else if (gimbal_behaviour == GIMBAL_MOTIONLESS)
    {
        gimbal_mode_set->gimbal_second_yaw_GM6020.gimbal_motor_mode = GIMBAL_MOTOR_ENCONDE;
        gimbal_mode_set->gimbal_pitch_j4310.gimbal_motor_mode = GIMBAL_MOTOR_ENCONDE;
    }
    else if (gimbal_behaviour == GIMBAL_THROUGH)
    {
        gimbal_mode_set->gimbal_second_yaw_GM6020.gimbal_motor_mode = GIMBAL_MOTOR_ENCONDE;
        gimbal_mode_set->gimbal_pitch_j4310.gimbal_motor_mode = GIMBAL_MOTOR_GYRO;
    }
    if (last_gimbal_behaviour == GIMBAL_AUTO_ATTACK && gimbal_behaviour != GIMBAL_AUTO_BACK)
    {
        gimbal_mode_set->gimbal_pitch_j4310.absolute_angle_set = gimbal_mode_set->gimbal_pitch_j4310.absolute_angle;
    }
    last_gimbal_behaviour = gimbal_behaviour;
}

/**
 * @brief                          (修改版)云台行为模式控制，云台pitch轴采用相对角度控制，云台yaw轴采用绝对角度控制,原因为pitch绝对角难以限制
 *
 * @param add_yaw                  yaw 轴的角度增量 为指针
 * @param add_pitch                pitch 轴的角度增量 为指针
 * @param gimbal_control_set       云台结构体指针
 */
void gimbal_behaviour_control_set(fp32* add_yaw, fp32* add_pitch, gimbal_control_t* gimbal_control_set)
{
    if (add_yaw == NULL || add_pitch == NULL || gimbal_control_set == NULL)
    {
        return;
    }
    // 判断云台模式，根据云台模式选择云台控制方式
    if (gimbal_behaviour == GIMBAL_ZERO_FORCE) // 无力模式云台无力
    {
        gimbal_zero_force_control(add_yaw, add_pitch, gimbal_control_set);
    }
    // else if (gimbal_behaviour == GIMBAL_INIT) // 初始化模式，云台初始化
    // {
    //     gimbal_init_control(add_yaw, add_pitch, gimbal_control_set);
    // }
    else if (gimbal_behaviour == GIMBAL_RC) // 遥控器控制模式,绝对角控制
    {
        gimbal_RC_control(add_yaw, add_pitch, gimbal_control_set);
    }
    else if (gimbal_behaviour == GIMBAL_MOTIONLESS) // 无信号下的控制,即无力
    {
        gimbal_motionless_control(add_yaw, add_pitch, gimbal_control_set);
    }
    else if (gimbal_behaviour == GIMBAL_AUTO_ATTACK) // 自动袭击模式
    {
        gimbal_auto_attack_control(add_yaw, add_pitch, gimbal_control_set);
    }
    else if (gimbal_behaviour == GIMBAL_AUTO_BACK)
    {
        gimbal_auto_attack_back_control(add_yaw, add_pitch, gimbal_control_set);
    }
    else if (gimbal_behaviour == GIMBAL_AUTO_SCAN) // 自动扫描模式
    {
        gimbal_auto_scan_control(add_yaw, add_pitch, gimbal_control_set);
    }
    else if (gimbal_behaviour == GIMBAL_AUTO_MOVE) // 自动跟随模式
    {
        gimbal_auto_move_control(add_yaw, add_pitch, gimbal_control_set);
    }
    else if (gimbal_behaviour == GIMBAL_THROUGH) // 自动跟随模式
    {
        gimbal_through_control(add_yaw, add_pitch, gimbal_control_set);
    }

}

/**
 * @brief          云台在某些行为下，需要底盘不动
 * @param[in]      none
 * @retval         1: no move 0:normal
 */

bool_t gimbal_cmd_to_chassis_stop(void)
{
    if (gimbal_behaviour == GIMBAL_INIT || gimbal_behaviour == GIMBAL_MOTIONLESS || gimbal_behaviour ==
        GIMBAL_ZERO_FORCE)
    {
        return 1;
    }
    else
    {
        return 0;
    }
}

/**
 * @brief          云台在某些行为下，需要射击停止
 * @param[in]      none
 * @retval         1: no move 0:normal
 */

bool_t gimbal_cmd_to_shoot_stop(void)
{
    if (gimbal_behaviour == GIMBAL_INIT || gimbal_behaviour == GIMBAL_ZERO_FORCE)
    {
        return 1;
    }
    else
    {
        return 0;
    }
}

/**
 * @brief          云台行为状态机设置.
 * @param[in]      gimbal_mode_set: 云台数据指针
 * @retval         none
 */
static void gimbal_behavour_set(gimbal_control_t* gimbal_mode_set)
{
    static int lose_time = 0;
    static uint8_t last_v = 0, now_v = 0;
    static bool_t gimbal_control_flag = 1, auto_gimbal_control_flag = false;
    now_v = (gimbal_mode_set->gimbal_vt13_ctrl->key & KEY_PRESSED_OFFSET_V) > 0 ? 1 : 0;
    if (now_v == 1 && last_v == 0)
    {
        gimbal_control_flag = !gimbal_control_flag;
    }
    if (gimbal_mode_set == NULL)
    {
        return;
    }
    if (gimbal_control.gimbal_vt13_ctrl->mouse_right != 0)
    {
        auto_gimbal_control_flag = true;
    }
    else
    {
        auto_gimbal_control_flag = false;
    }
    gimbal_control.auto_flag = auto_gimbal_control_flag;
    // 判断是否为初始化模式
    if (gimbal_behaviour == GIMBAL_INIT)
    {
        // 初始化时间
        static int init_time = 0;
        if (switch_is_up(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[3]))
        {
            // 停止初始化
            init_time = 0;
        }
        else
        {
            init_time++; // 初始化时间增加
            // 是否初始化完成
            if (gimbal_mode_set->gimbal_pitch_j4310.dm_gimbal_motor.Rx_Data.Now_Angle < 0.1 &&
                gimbal_mode_set->gimbal_pitch_j4310.dm_gimbal_motor.Rx_Data.Now_Angle > -0.1 ||
                gimbal_mode_set->gimbal_second_yaw_GM6020.GM6020.Rx_Data.Now_Angle > -0.1 &&
                gimbal_mode_set->gimbal_second_yaw_GM6020.GM6020.Rx_Data.Now_Angle < 0.1)
            {
                // 初始化未完成，判断初始化时间
                if (init_time >= GIMBAL_INIT_TIME)
                {
                    // 不进行任何行为，直接判断进入其他模式,计时归零
                    init_time = 0;
                    gimbal_init_finish_flag = 1;
                }
                else
                {
                    // 退出模式选择，依旧为初始化模式
                    return;
                }
            }
            else
            {
                //初始化次数
                static int init_finish_count = 0;
                init_finish_count++;

                // 初始化完成,计时归零,重新计时
                init_time = 0;
                // 标志初始化完成
                gimbal_init_finish_flag = 1;
                if (init_finish_count == 1)
                {
                    // 保留数据 -- 记录场地正方向
                    gimbal_mode_set->yaw_positive_direction = gimbal_mode_set->gimbal_second_yaw_GM6020.
                                                                               absolute_angle_set;
                }
            }
        }
    }
    if (switch_is_up(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[3]) || gimbal_control_flag == 0)
    {
        // 遥控器控制模式
        gimbal_behaviour = GIMBAL_ZERO_FORCE;
    }
    //	if(switch_is_mid(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[3])
    //		&& switch_is_up(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[1])
    //		&& switch_is_up(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[2])
    //	    && switch_is_up(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[4]))
    //	{
    //		static uint8_t INIT_value = 0;
    //		gimbal_behaviour = GIMBAL_INIT;
    //	}
    else if (switch_is_mid(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[3])
        && switch_is_down(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[1])
        && switch_is_up(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[2])
        && switch_is_up(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[4])
        || switch_is_mid(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[3])
        && switch_is_down(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[1])
        && switch_is_up(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[2])
        && switch_is_down(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[4])
        || switch_is_mid(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[3])
        && switch_is_down(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[1])
        && switch_is_down(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[2])
        && switch_is_up(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[4])
        || switch_is_down(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[3])
        && switch_is_down(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[1])
        && switch_is_up(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[2])
        && switch_is_up(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[4]))
    {
        // 切换到遥控器控制模式
        if (auto_gimbal_control_flag == true && judge_appear_target_any())
        {
            gimbal_behaviour = GIMBAL_AUTO_ATTACK;
        }
        else
        {
            gimbal_behaviour = GIMBAL_RC;
            // gimbal_behaviour = GIMBAL_AUTO_BACK;
        }
    }
    else if (switch_is_down(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[3])
        && switch_is_down(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[1])
        && switch_is_down(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[2])
        && switch_is_down(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[4])) {
        //        if (judge_vision_appear_target())           // 识别到目标
        if (can_comm.Rx_Data.through_flag != true){
            if (judge_appear_target_any())
            {
                gimbal_behaviour = GIMBAL_AUTO_ATTACK; // 云台自动袭击模式
            }
            else if (judge_appear_target_back())
            {
                gimbal_behaviour = GIMBAL_AUTO_BACK;
            }
            else
            {
                gimbal_behaviour = GIMBAL_AUTO_SCAN; // 云台扫描模式
            }
        }
        else
            {
                gimbal_behaviour = GIMBAL_THROUGH;
            }
    }

    else if (switch_is_down(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[3])
        && switch_is_down(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[1])
        && switch_is_down(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[2])
        && switch_is_up(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[4]) ||
        switch_is_down(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[3])
        && switch_is_up(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[1])
        && switch_is_down(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[2])
        && switch_is_up(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[4])||
        switch_is_down(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[3])
        && switch_is_up(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[1])
        && switch_is_down(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[2])
        && switch_is_down(gimbal_mode_set->gimbal_rc_ctrl->RC.sw[4]))
    {
        if (judge_appear_target_any())
        {
            gimbal_behaviour = GIMBAL_AUTO_ATTACK;
        }
        else if (judge_appear_target_back())
        {
            gimbal_behaviour = GIMBAL_AUTO_BACK;
        }
        else
        {
            gimbal_behaviour = GIMBAL_RC;
        }
        // gimbal_behaviour = GIMBAL_RC;
    }
    else
    {
        gimbal_behaviour = GIMBAL_ZERO_FORCE;
    }

    last_v = now_v;

    // 遥控器报错处理
    //    if (toe_is_error(DBUS_TOE))
    //    {
    //        gimbal_behaviour = GIMBAL_ZERO_FORCE;
    //    }

    // 判断进入初始化模式
    static gimbal_behaviour_e last_gimbal_behaviour = GIMBAL_ZERO_FORCE;
    // 判断云台从无力模式转为其他模式,进入初始化状态
    if (last_gimbal_behaviour == GIMBAL_ZERO_FORCE && gimbal_behaviour != GIMBAL_ZERO_FORCE)
    {
        gimbal_behaviour = GIMBAL_INIT;
        // 标志初始化未完成
        gimbal_init_finish_flag = 0;
    }

    // 判断是否发生云台从其他模式切入自动扫描模式模式
    if (last_gimbal_behaviour != GIMBAL_AUTO_SCAN && gimbal_behaviour == GIMBAL_AUTO_SCAN)
    {
        if (gimbal_init_finish_flag == 1)
        {
            // 用于自动扫描 -- 重新初始化扫描初始时间
            gimbal_mode_set->gimbal_auto_scan.scan_begin_time = TIME_MS_TO_S(HAL_GetTick());

            gimbal_mode_set->gimbal_auto_scan.scan_transit_time = (asinf(
                    (gimbal_mode_set->gimbal_pitch_j4310.absolute_angle - gimbal_mode_set->gimbal_auto_scan.
                        pitch_center_value) / gimbal_mode_set->gimbal_auto_scan.pitch_range)) / gimbal_mode_set->
                gimbal_auto_scan.scan_pitch_frequency;
        }
        else
        {
            gimbal_mode_set->gimbal_auto_scan.scan_begin_time = 0.0f;
            gimbal_mode_set->gimbal_auto_scan.scan_transit_time = 0.0f;
        }
    }
    // 保存历史数据
    last_gimbal_behaviour = gimbal_behaviour;
}

/**
 * @brief          当云台行为模式是GIMBAL_ZERO_FORCE, 这个函数会被调用,云台控制模式是raw模式.原始模式意味着
 *                 设定值会直接发送到CAN总线上,这个函数将会设置所有为0.
 */
static void gimbal_zero_force_control(fp32* yaw, fp32* pitch, gimbal_control_t* gimbal_control_set)
{
    if (yaw == NULL || pitch == NULL || gimbal_control_set == NULL)
    {
        return;
    }
    gimbal_control_set->auto_mod = 0;
    *yaw = 0.0f;
    *pitch = 0.0f;
}

/**
 * @brief          云台控制，电机是角度控制，遥控器控制数据
 */

void gimbal_RC_control(fp32* yaw, fp32* pitch, gimbal_control_t* gimbal_control_set)
{
    gimbal_control_set->auto_mod = 0;

    static float yaw_channel_RC;
    static float pitch_channel_RC;
    extern vision_rxfifo_t* vision_rx;

    // 遥控器控制
    yaw_channel_RC = -gimbal_control_set->gimbal_rc_ctrl->RC.ch[4];
    pitch_channel_RC = gimbal_control_set->gimbal_rc_ctrl->RC.ch[3];

    //死区限制，因为遥控器可能存在差异 摇杆在中间，其值不为0
    yaw_channel_RC = Float_Math_Abs(yaw_channel_RC) > DR16_Rocker_Dead_Zone ? yaw_channel_RC : 0.0f;
    pitch_channel_RC = Float_Math_Abs(pitch_channel_RC) > DR16_Rocker_Dead_Zone ? pitch_channel_RC : 0.0f;

    *yaw = yaw_channel_RC * DR16_Rocker_Yaw_Resolution - gimbal_control_set->gimbal_vt13_ctrl->mouse_x * SENSITIVITY_X;
    *pitch = -pitch_channel_RC * DR16_Rocker_Pitch_Resolution + (-gimbal_control_set->gimbal_vt13_ctrl->mouse_y * SENSITIVITY_Y);

}

/**
 * @brief          云台进入遥控器无输入控制，电机是相对角度控制，
 */
static void gimbal_motionless_control(fp32* yaw, fp32* pitch, gimbal_control_t* gimbal_control_set)
{
    if (yaw == NULL || pitch == NULL || gimbal_control_set == NULL)
    {
        return;
    }
    *yaw = 0.0f;
    *pitch = 0.0f;
}
static void gimbal_through_control(fp32* yaw, fp32* pitch, gimbal_control_t* gimbal_control_set)
{
    if (yaw == NULL || pitch == NULL || gimbal_control_set == NULL)
    {
        return;
    }
    gimbal_control_set->auto_mod = 1;
    *yaw = 0.0f;
    *pitch = 0.0f;
}

/**
 * @brief                     云台进入自动袭击模式，云台姿态受视觉上位机控制，电机是绝对角度控制
 *
 * @param yaw                 yaw 轴角度增量
 * @param pitch               pitch 轴角度增量
 * @param gimbal_control_set  云台指针
 */
static void gimbal_auto_attack_back_control(fp32* yaw, fp32* pitch, gimbal_control_t* gimbal_control_set)
{
    gimbal_control_set->auto_mod = 1;

    // yaw pitch 轴设定值与当前值的差值
    fp32 pitch_error = 0;
    fp32 yaw_error = 0;

    // pitch轴yaw轴设定角度
    fp32 pitch_set_angle = 0;
    fp32 yaw_now_angle = 0;
    fp32 yaw_set_angle = 0;
    static fp32 last_yaw = 0;

    // 计算过去设定角度与当前角度之间的差值
    yaw_error = gimbal_control_set->gimbal_second_yaw_GM6020.absolute_angle_set - gimbal_control_set->
        gimbal_second_yaw_GM6020.absolute_angle;
    pitch_error = gimbal_control_set->gimbal_pitch_j4310.absolute_angle_set - gimbal_control_set->gimbal_pitch_j4310.
        absolute_angle;
    //
    // if(vision_control)
    yaw_set_angle = gimbal_control_set->gimbal_second_yaw_GM6020.GM6020.Target_Angle;
    yaw_now_angle = gimbal_control_set->gimbal_second_yaw_GM6020.GM6020.INS_point->Yaw;
    pitch_set_angle = gimbal_control_set->gimbal_vision_point->gimbal_pitch;
    // 赋值增量

    *yaw = gimbal_control_set->gimbal_second_yaw_GM6020.GM6020.INS_point->Yaw + PI;

    *pitch = gimbal_control_set->gimbal_pitch_j4310.absolute_angle;


    last_yaw = yaw_set_angle;
}

/**
 * @brief                     云台进入自动袭击模式，云台姿态受视觉上位机控制，电机是绝对角度控制
 *
 * @param yaw                 yaw 轴角度增量
 * @param pitch               pitch 轴角度增量
 * @param gimbal_control_set  云台指针
 */
static void gimbal_auto_attack_control(fp32* yaw, fp32* pitch, gimbal_control_t* gimbal_control_set)
{
    gimbal_control_set->auto_mod = 1;

    // yaw pitch 轴设定值与当前值的差值
    fp32 pitch_error = 0;
    fp32 yaw_error = 0;

    // pitch轴yaw轴设定角度
    fp32 pitch_set_angle = 0;
    fp32 yaw_set_angle = 0;
    static fp32 last_yaw = 0;

    // 计算过去设定角度与当前角度之间的差值
    yaw_error = gimbal_control_set->gimbal_second_yaw_GM6020.absolute_angle_set - gimbal_control_set->
        gimbal_second_yaw_GM6020.absolute_angle;
    pitch_error = gimbal_control_set->gimbal_pitch_j4310.absolute_angle_set - gimbal_control_set->gimbal_pitch_j4310.
        absolute_angle;
    //
    // if(vision_control)
    yaw_set_angle = gimbal_control_set->gimbal_vision_point->gimbal_yaw;
    pitch_set_angle = gimbal_control_set->gimbal_vision_point->gimbal_pitch;
    // 赋值增量

    *yaw = yaw_set_angle;
    *pitch = pitch_set_angle;


    last_yaw = yaw_set_angle;
}

/**
 * @brief                     云台进入自动扫描模式，云台yaw轴pitch轴浮动扫描
 *
 * @param yaw                 yaw 轴角度增量
 * @param pitch               pitch 轴角度增量
 * @param gimbal_control_set  云台指针
 */
static void gimbal_auto_scan_control(fp32* yaw, fp32* pitch, gimbal_control_t* gimbal_control_set)
{
    // if(can_comm.Rx_Data.scan_range != 1)// 1
    // {
    bool mod1, mod2 = 0;
    gimbal_control_set->auto_mod = 0;

    // yaw pitch 轴设定值与当前值的差值
    fp32 pitch_error = 0;
    fp32 yaw_error = 0;

    // pitch轴yaw轴设定角度
    fp32 pitch_set_angle = 0;
    fp32 yaw_set_angle = 0;
    fp32 abs_yaw_set_angle;
    fp32 yaw_add = 0;

    //pitch轴扫描参数
    static fp32 pitch_range, scan_pitch_frequency, scan_run_time, pitch_center_value = 0;
    static fp32 yaw_range, scan_yaw_frequency, yaw_center_value = 0;

    // gimbal_control_set->gimbal_auto_scan.pitch_center_value = 0.15f; //-0.105f; // 0.15f
    // gimbal_control_set->gimbal_auto_scan.pitch_center_value = 0.15f;
    // gimbal_control_set->gimbal_auto_scan.yaw_center_value = (gimbal_control_set->gimbal_second_yaw_GM6020.
    //     max_absolute_angle + gimbal_control_set->gimbal_second_yaw_GM6020.min_absolute_angle) / 2;


    // 自动扫描设置浮动值
    fp32 auto_scan_AC_set_yaw = 0;
    fp32 auto_scan_AC_set_pitch = 0;
    // 计算过去设定角度与当前角度之间的差值
    yaw_error = gimbal_control_set->gimbal_second_yaw_GM6020.absolute_angle_set - gimbal_control_set->
        gimbal_second_yaw_GM6020.absolute_angle;
    pitch_error = gimbal_control_set->gimbal_pitch_j4310.absolute_angle_set - gimbal_control_set->gimbal_pitch_j4310.
        absolute_angle;

    // 计算运行时间
    gimbal_control_set->gimbal_auto_scan.scan_run_time = TIME_MS_TO_S(HAL_GetTick()) - gimbal_control_set->
        gimbal_auto_scan.scan_begin_time;

    //临时变量赋值
    pitch_range = gimbal_control_set->gimbal_auto_scan.pitch_range;
    // pitch_range = 0.2f;
    // scan_pitch_frequency = gimbal_control_set->gimbal_auto_scan.scan_pitch_frequency;
    scan_pitch_frequency = gimbal_control_set->gimbal_auto_scan.scan_pitch_frequency;
    pitch_center_value = gimbal_control_set->gimbal_auto_scan.pitch_center_value;

    yaw_range = gimbal_control_set->gimbal_auto_scan.yaw_range;
    yaw_center_value = gimbal_control_set->gimbal_auto_scan.yaw_center_value;
    scan_yaw_frequency = gimbal_control_set->gimbal_auto_scan.scan_yaw_frequency;

    scan_run_time = gimbal_control_set->gimbal_auto_scan.scan_run_time;

    scan_control_set(&auto_scan_AC_set_pitch, gimbal_control_set->gimbal_auto_scan.pitch_range,
                     gimbal_control_set->gimbal_auto_scan.scan_pitch_frequency,
                     gimbal_control_set->gimbal_auto_scan.scan_run_time);

    scan_control_set(&auto_scan_AC_set_yaw, gimbal_control_set->gimbal_auto_scan.yaw_range,
                     gimbal_control_set->gimbal_auto_scan.scan_yaw_frequency,
                     gimbal_control_set->gimbal_auto_scan.scan_run_time);

    pitch_set_angle = auto_scan_AC_set_pitch + gimbal_control_set->gimbal_auto_scan.pitch_center_value;
    yaw_set_angle = auto_scan_AC_set_yaw + gimbal_control_set->gimbal_auto_scan.yaw_center_value;

    first_order_filter_cali(&gimbal_control_set->gimbal_auto_scan.pitch_auto_scan_first_order_filter, pitch_set_angle);
    first_order_filter_cali(&gimbal_control_set->gimbal_auto_scan.yaw_auto_scan_first_order_filter, yaw_set_angle);

    pitch_set_angle = pitch_range * arm_sin_f32(scan_pitch_frequency * scan_run_time + PI) + pitch_center_value;
    yaw_set_angle = yaw_range * arm_sin_f32(scan_yaw_frequency * scan_run_time + PI) + yaw_center_value;

    abs_yaw_set_angle = Math_Modulus_Normalization(
        gimbal_control_set->gimbal_auto_scan.yaw_auto_scan_first_order_filter.out + gimbal_control_set->
        gimbal_second_yaw_GM6020.absolute_angle - gimbal_control_set->gimbal_second_yaw_GM6020.relative_angle, 2 * PI);


     yaw_add = 0;

     *yaw = yaw_add;
    //*yaw = abs_yaw_set_angle - gimbal_control_set->gimbal_second_yaw_GM6020.absolute_angle - yaw_error;
    *pitch = gimbal_control_set->gimbal_auto_scan.pitch_auto_scan_first_order_filter.out - gimbal_control_set->
        gimbal_pitch_j4310.absolute_angle - pitch_error;
    // }
    // else
    // {
    //     bool mod1,mod2 = 0;
    //     gimbal_control_set->auto_mod = 0;
    //
    //     // yaw pitch 轴设定值与当前值的差值
    //     fp32 pitch_error = 0;
    //     fp32 yaw_error = 0;
    //
    //     // pitch轴yaw轴设定角度
    //     fp32 pitch_set_angle = 0;
    //     fp32 yaw_add = 0;
    //
    //     //pitch轴扫描参数
    //     static fp32 pitch_range, scan_pitch_frequency, scan_run_time, pitch_center_value = 0;
    //     static fp32 yaw_range, scan_yaw_frequency, yaw_center_value = 0;
    //
    //     // 视觉模式判断pitch轴扫描中值
    //     //    if (gimbal_control_set->gimbal_vision_point->robot_mode == ATTACK_ENEMY_OUTPOST)
    //     //    {
    //     //        gimbal_control_set->gimbal_auto_scan.pitch_center_value = -0.15f;
    //     //    }
    //     //    else
    //     //    {
    //     //        gimbal_control_set->gimbal_auto_scan.pitch_center_value = 0.15f;
    //     //        gimbal_control_set->gimbal_auto_scan.yaw_center_value = 0.0f;
    //     //    }
    //     gimbal_control_set->gimbal_auto_scan.pitch_center_value = -0.3f; // 0.3f
    //     // gimbal_control_set->gimbal_auto_scan.pitch_center_value = 0.15f;
    //     gimbal_control_set->gimbal_auto_scan.yaw_center_value = 0.0f;
    //
    //     pitch_error = gimbal_control_set->gimbal_pitch_j4310.absolute_angle_set - gimbal_control_set->gimbal_pitch_j4310.absolute_angle;
    //
    //     // 自动扫描设置浮动值
    //     fp32 auto_scan_AC_set_yaw = 0;
    //     fp32 auto_scan_AC_set_pitch = 0;
    //     // 计算过去设定角度与当前角度之间的差值
    //     yaw_error = gimbal_control_set->gimbal_second_yaw_j4310.absolute_angle_set - gimbal_control_set->gimbal_second_yaw_j4310.absolute_angle;
    //     pitch_error = gimbal_control_set->gimbal_pitch_j4310.absolute_angle_set - gimbal_control_set->gimbal_pitch_j4310.absolute_angle;
    //
    //     // 计算运行时间
    //     gimbal_control_set->gimbal_auto_scan.scan_run_time = TIME_MS_TO_S(HAL_GetTick()) - gimbal_control_set->gimbal_auto_scan.scan_begin_time;
    //
    //     //临时变量赋值13.25+3.17+8.41+0.37+
    //     pitch_range = gimbal_control_set->gimbal_auto_scan.pitch_range;
    //     scan_pitch_frequency = gimbal_control_set->gimbal_auto_scan.scan_pitch_frequency;
    //     pitch_center_value = gimbal_control_set->gimbal_auto_scan.pitch_center_value;
    //
    //     yaw_range = gimbal_control_set->gimbal_auto_scan.yaw_range;
    //     yaw_center_value = gimbal_control_set->gimbal_auto_scan.yaw_center_value;
    //     scan_yaw_frequency = gimbal_control_set->gimbal_auto_scan.scan_yaw_frequency;
    //
    //     scan_run_time = gimbal_control_set->gimbal_auto_scan.scan_run_time;
    //
    //     scan_control_set(&auto_scan_AC_set_pitch, gimbal_control_set->gimbal_auto_scan.pitch_range, gimbal_control_set->gimbal_auto_scan.scan_pitch_frequency, gimbal_control_set->gimbal_auto_scan.scan_run_time);
    //
    //     pitch_set_angle = auto_scan_AC_set_pitch + gimbal_control_set->gimbal_auto_scan.pitch_center_value;
    //
    //
    //     first_order_filter_cali(&gimbal_control_set->gimbal_auto_scan.pitch_auto_scan_first_order_filter, pitch_set_angle);
    //
    //     pitch_set_angle = pitch_range * arm_sin_f32(scan_pitch_frequency * scan_run_time + PI) + pitch_center_value;
    //
    //     if(gimbal_control_set->gimbal_second_yaw_j4310.dm_gimbal_1_To_4motor.Rx_Data.Now_Angle >= -0.01f && gimbal_control_set->gimbal_second_yaw_j4310.dm_gimbal_1_To_4motor.Rx_Data.Now_Angle <= 0.01f && mod1 == 0 && mod2 == 1)
    //     {
    //         mod1 = 0;
    //         mod2 = 0;
    //     }
    //     else if(gimbal_control_set->gimbal_second_yaw_j4310.dm_gimbal_1_To_4motor.Rx_Data.Now_Angle >= -0.01f && gimbal_control_set->gimbal_second_yaw_j4310.dm_gimbal_1_To_4motor.Rx_Data.Now_Angle <= 0.01f && mod1 == 1 && mod2 == 0)
    //     {
    //         mod1 = 1;
    //         mod2 = 1;
    //     }
    //     else if(gimbal_control_set->gimbal_second_yaw_j4310.dm_gimbal_1_To_4motor.Rx_Data.Now_Angle <= (-PI/2) && mod1 == 0 && mod2 == 0)
    //     {
    //         mod1 = 1;
    //         mod2 = 0;
    //     }
    //     else if(gimbal_control_set->gimbal_second_yaw_j4310.dm_gimbal_1_To_4motor.Rx_Data.Now_Angle >= (PI/2) &&  mod1 == 1 && mod2 == 1)
    //     {
    //         mod1 = 0;
    //         mod2 = 1;
    //     }
    //
    //     static int mod = 0;
    //     if(gimbal_control_set->gimbal_second_yaw_j4310.dm_gimbal_1_To_4motor.Rx_Data.Now_Angle < gimbal_control_set->first_pos - 2.55f)
    //     {
    //         mod = 0;
    //
    //     }
    //     else if(gimbal_control_set->gimbal_second_yaw_j4310.dm_gimbal_1_To_4motor.Rx_Data.Now_Angle > gimbal_control_set->first_pos + 2.55f)
    //     {
    //         mod = 1;
    //     }
    //
    //     if(mod == 0)
    //     {
    //         yaw_add = 0.0009f;
    //     }
    //     else if(mod == 1)
    //     {
    //         yaw_add = -0.0009f;
    //     }
    //
    //     // yaw_add = -0.0009f;
    //
    //     *yaw = yaw_add;
    //     *pitch = gimbal_control_set->gimbal_auto_scan.pitch_auto_scan_first_order_filter.out - gimbal_control_set->gimbal_pitch_j4310.absolute_angle - pitch_error;
    // }
}

/**
 * @brief                     云台进入自动移动模式，云台姿态受命令，电机是绝对角度控制
 *
 * @param yaw                 yaw 轴角度增量
 * @param pitch               pitch 轴角度增量
 * @param gimbal_control_set  云台指针
 */
static void gimbal_auto_move_control(fp32* yaw, fp32* pitch, gimbal_control_t* gimbal_control_set)
{
    // yaw pitch 轴设定值与当前值的差值
    fp32 pitch_error = 0;
    fp32 yaw_error = 0;

    // pitch轴yaw轴设定角度
    fp32 pitch_set_angle = 0;
    fp32 yaw_set_angle = 0;

    // 计算过去设定角度与当前角度之间的差值
    yaw_error = gimbal_control_set->gimbal_second_yaw_GM6020.absolute_angle_set - gimbal_control_set->
        gimbal_second_yaw_GM6020.absolute_angle;
    pitch_error = gimbal_control_set->gimbal_pitch_j4310.absolute_angle_set - gimbal_control_set->gimbal_pitch_j4310.
        absolute_angle;
    //  获取上位机视觉数据
    //    yaw_set_angle = gimbal_control_set->auto_move_point->command_yaw;
    pitch_set_angle = 0.0f;

    // 赋值增量
    *yaw = yaw_set_angle - gimbal_control_set->gimbal_second_yaw_GM6020.absolute_angle - yaw_error;
    *pitch = pitch_set_angle - gimbal_control_set->gimbal_pitch_j4310.absolute_angle - pitch_error;
}

/**
 * @brief          云台初始化控制，电机是陀螺仪角度控制，云台先抬起pitch轴，后旋转yaw轴
 */
// static void gimbal_init_control(fp32 *yaw, fp32 *pitch, gimbal_control_t *gimbal_control_set)
// {
//     if (yaw == NULL || pitch == NULL || gimbal_control_set == NULL)
//     {
//         return;
//     }
//     // 初始化状态控制量计算
//     if (fabs(INIT_PITCH_SET - gimbal_control_set->gimbal_pitch_j4310.absolute_angle) > GIMBAL_INIT_ANGLE_ERROR) // pitch轴回正
//     {
//         *pitch = (INIT_PITCH_SET - gimbal_control_set->gimbal_pitch_j8009.absolute_angle) * GIMBAL_INIT_PITCH_SPEED;
//         *yaw = 0.0f;
//     }
//     else // yaw轴回归初始值
//     {
//         static fp32 yaw_error = 0;
//         yaw_error = gimbal_control_set->gimbal_yaw_j8009.absolute_angle_set - gimbal_control_set->gimbal_yaw_motor.absolute_angle;
//         // pitch轴保持不变yaw轴回归中值
//         *pitch = (INIT_PITCH_SET - gimbal_control_set->gimbal_pitch_j4310.absolute_angle) * GIMBAL_INIT_PITCH_SPEED;
//         // yaw轴绝对角计算控制yaw轴正方向
//         *yaw = (gimbal_control_set->gimbal_yaw_j8009.frist_ecd - gimbal_control_set->gimbal_yaw_j8009.gimbal_motor_measure->ecd) * MOTOR_ECD_TO_RAD - yaw_error;
//     }
// }


void scan_control_set(fp32* gimbal_set, fp32 range, fp32 period, fp32 run_time)
{
    // 计算单次运行的步长
    fp32 step = 4.0f * range / period;

    // 处理运行时间，将运行时间处理到一个周期内
    fp32 calc_time = run_time - period * ((int16_t)(run_time / period));
    // 判断当前时间所处的位置，根据当前位置，判断数值计算方向
    if (calc_time < 0.25f * period)
    {
        *gimbal_set = step * calc_time;
    }
    else if (0.25f * period <= calc_time && calc_time < 0.75f * period)
    {
        *gimbal_set = -(step * calc_time) + 2 * range;
    }
    else if (0.75f * period <= calc_time)
    {
        *gimbal_set = step * calc_time - 4 * range;
    }

    // 判断云台设置浮动角度是否超过最大值,限制最大值
    if (*gimbal_set >= range)
    {
        *gimbal_set = range;
    }
    else if (*gimbal_set <= -range)
    {
        *gimbal_set = -range;
    }
}


bool_t gimbal_control_vision_task(void)
{
    return gimbal_init_finish_flag;
}

float angle_diff(float a, float b)
{
    float diff = a - b;
    while (diff > PI)
        diff -= 2 * PI;
    while (diff < -PI)
        diff += 2 * PI;
    return diff;
}

void enter_cruise_mode(gimbal_control_t* gimbal_control_set, float current_angle)
{
    // 规范角度到[-π, π]
    current_angle = fmodf(current_angle + PI, 2 * PI) - PI;

    // 计算相位对应的时间偏移
    float normalized = (current_angle + PI) / (2 * PI);
    float t_prime_pitch, t_prime_yaw = 0;

    if (normalized <= 0.5f)
    {
        // 上升阶段
        t_prime_pitch = normalized * gimbal_control_set->gimbal_auto_scan.scan_pitch_frequency / 2;
    }
    else
    {
        // 下降阶段
        t_prime_pitch = (normalized - 0.5f) * gimbal_control_set->gimbal_auto_scan.scan_pitch_frequency / 2 +
            gimbal_control_set->gimbal_auto_scan.scan_pitch_frequency / 2;
    }

    if (normalized <= 0.5f)
    {
        // 上升阶段
        t_prime_yaw = normalized * gimbal_control_set->gimbal_auto_scan.scan_yaw_frequency / 2;
    }
    else
    {
        // 下降阶段
        t_prime_yaw = (normalized - 0.5f) * gimbal_control_set->gimbal_auto_scan.scan_yaw_frequency / 2 +
            gimbal_control_set->gimbal_auto_scan.scan_yaw_frequency / 2;
    }

    // 设置起始时间偏移
    gimbal_control_set->gimbal_auto_scan.scan_begin_time = HAL_GetTick() - (uint32_t)(t_prime_pitch * 1000);
}

gimbal_behaviour_e get_behaviour(void)
{
    return gimbal_behaviour;
}
