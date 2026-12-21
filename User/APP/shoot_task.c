/**
 * @file shoot_task.c
 * @author yuanluochen
 * @brief 哨兵发弹任务，接收视觉任务指令发送弹丸
 * @version 0.1
 * @date 2023-05-11
 *
 * @copyright Copyright (c) 2023
 *
 */
#include "shoot_task.h"
#include "cmsis_os.h"
#include "arm_math.h"
#include "user_lib.h"
#include "referee.h"
#include "gimbal_behaviour.h"
#include "stm32.h"
#include "vision_task.h"
#include "Sliding.h"
/*----------------------------------宏定义---------------------------*/
#define shoot_laser_on() laser_on()                                              // 激光开启宏定义
#define shoot_laser_off() laser_off()                                            // 激光关闭宏定义
#define BUTTEN_TRIG_PIN HAL_GPIO_ReadPin(BUTTON_TRIG_GPIO_Port, BUTTON_TRIG_Pin) // 微动开关IO
#define trigger_motor(speed) trigger_control.trigger_speed_set = speed           // 开启拨弹电机
/*----------------------------------内部函数---------------------------*/
/**
 * @brief   射击状态机
 */
static void Shoot_Set_Mode(void);
/**
 * @brief   射击数据更新
 */
static void Shoot_Feedback_Update(void);
/** @brief   摩擦轮控制循环
 */
static void fric_control_loop(fric_move_t *fric_move_control_loop);
/**
 * @brief 拨弹盘控制循环
 *
 */
static void trigger_control_loop(Shoot_Motor_t* trigger_move_control_loop);

/**
 * @brief 设置发射控制模式
 *
 */
static void shoot_set_control_mode(fric_move_t* fric_set_control);

/**
 * @brief 射击模式切换数据过渡
 *
 */
static void Shoot_Mode_Change_Transit(void);

/**
 * @brief 判断是否卡弹
 *
 * @param trigger_stuck 卡弹结构体
 * @return bool_t 返回1 卡弹 返回0 不卡弹
 */
static void trigger_motor_turn_back(void);

/**
 * @brief 设置射击频率
 *
 * @return float 返回目标速度
 */
float Shoot_Set_freq(bool shoot_flag);

/**
 * @brief  射击初始化
 */
void Shoot_Init(void);

void Shoot_Control_Loop(void);

void Shoot_Keep_Alive();



/*----------------------------------内部变量---------------------------*/
fp32 fric;
/*----------------------------------结构体------------------------------*/
Shoot_Motor_t trigger_motor;                                  // 拨弹轮数据
fric_move_t fric_move;                                        // 发射控制

/* Left/right friction wheel velocity Super-Twisting SMC controllers (output in A) */
cSMC left_fric_smc;
cSMC right_fric_smc;

/* Online tuning struct for friction wheel Super-Twisting SMC (tuned from Sentinel PID KP=0.40, MAX_OUT=20A) */
fric_tune_t fric_tune = {
    .switch_func   = SWITCH_SIGMOID,
    .J             = 0.01f,    /* Equivalent inertia (with 1/Kt scaling) */
    .K             = 35.0f,    /* Linear reaching gain (J*K = 0.35 A/(rad/s), matched to Sentinel PID KP=0.40) */
    .k1            = 50.0f,    /* Super-Twisting |s|^(1/2) gain (J*k1 = 0.50, fast over-bullet recovery) */
    .k2            = 600.0f,   /* Super-Twisting integral gain (J*k2 = 6.0 A/s, compensates steady-state drag) */
    .sigmoid_a     = 0.1f,     /* Sigmoid slope: smooth around s=0 to avoid idle chattering */
    .u_max         = 20.0f,    /* SMC internal limit (A) */
    .current_limit = 20.0f,    /* Final target current limit (A) */
};

static void fric_tune_sync(void)
{
    cSMC *smcs[2] = { &left_fric_smc, &right_fric_smc };
    for (int i = 0; i < 2; i++)
    {
        if (fric_tune.switch_func <= (uint8_t)SWITCH_SIGN)
        {
            smcs[i]->smc.switch_func = (SwitchFunc)fric_tune.switch_func;
        }
        if (fric_tune.J >= 0.0f)         smcs[i]->smc.param.J = fric_tune.J;
        if (fric_tune.K >= 0.0f)         smcs[i]->smc.param.K = fric_tune.K;
        if (fric_tune.k1 >= 0.0f)        smcs[i]->smc.param.k1 = fric_tune.k1;
        if (fric_tune.k2 >= 0.0f)        smcs[i]->smc.param.k2 = fric_tune.k2;
        if (fric_tune.sigmoid_a >= 0.0f) smcs[i]->smc.param.sigmoid_a = fric_tune.sigmoid_a;
        if (fric_tune.u_max >= 0.0f)     smcs[i]->smc.u_max = fric_tune.u_max;
    }
}
/*----------------------------------外部变量---------------------------*/
extern ExtY_stm32 stm32_Y_shoot;
extern ext_power_heat_data_t power_heat_data;//机器人当前的功率状态，主要判断枪口热量
extern uint8_t Motor_Status[15];
/*---------------------------------------------------------------------*/
// 控制模式
shoot_mode_e shoot_mode = SHOOT_STOP;                             // 此次射击模式
shoot_mode_e last_shoot_mode = SHOOT_STOP;                        // 上次射击模式
shoot_control_mode_e shoot_control_mode = SHOOT_STOP_CONTROL;     // 射击控制模式
shoot_init_state_e shoot_init_state = SHOOT_INIT_UNFINISH;        // 射击初始化枚举体
shoot_motor_control_mode_e fric_motor_mode = SHOOT_MOTOR_STOP;    // 摩擦轮电机
shoot_motor_control_mode_e trigger_motor_mode = SHOOT_MOTOR_STOP; // 拨弹盘电机
shoot_motor_control_mode_e last_trigger_motor_mode = SHOOT_MOTOR_STOP; // 拨弹盘电机


/**
 * @brief          射击任务，间隔 GIMBAL_CONTROL_TIME 1ms
 * @param[in]      pvParameters: 空
 * @retval         none
 */
void Shoot_Task(void const *pvParameters)
{
    vTaskDelay(GIMBAL_TASK_INIT_TIME);
    //射击初始化
    Shoot_Init();
    PID_Set_Integral_Error(&fric_move.trigger_motor_dm_1_to_4.Omega_PID,0.0f);
    PID_Set_Integral_Error(&fric_move.trigger_motor_dm_1_to_4.Angle_PID,0.0f);
    while (1)
    {
        //设置发射模式
        Shoot_Set_Mode();
        // 模式切换数据过渡,主要PID清除，防止数据积累引发电机反转
        Shoot_Mode_Change_Transit();
        //发射数据更新
        Shoot_Feedback_Update();
        //设置射击控制量
        Shoot_set_control();
        //射击控制循环
        Shoot_Control_Loop();
        //判断电机在线
        Shoot_Keep_Alive();
        vTaskDelay(SHOOT_TASK_DELAY_TIME);
    }
}
/**
 * @brief          射击初始化，初始化PID，遥控器指针，电机指针
 * @param[in]      void
 * @retval         返回空
 */
void Shoot_Init(void)
{
    fric_move.laster_add = 0;
    trigger_motor.move_flag = 1;
    // 初始化PID
    stm32_shoot_pid_init();
    //摩擦轮电机PID清除
    stm32_step_shoot_pid_clear();

    //电机初始化
    Motor_DM_Normal_Init(&fric_move.trigger_motor_dm_normal, &hfdcan2, 0x33, 0x03, Motor_DM_Control_Method_NORMAL_MIT,4 * PI, 30.0f, 10.0f, 3.0f);
    // Motor_DM_1_To_4_Init(&fric_move.trigger_motor_dm_1_to_4, &hfdcan3, Motor_DM_ID_0x307 , Motor_DM_Control_Method_1_TO_4_OMEGA, 0, 8.3f);
    // Motor_C610_Init(&fric_move.trigger_motor, &hfdcan3, CAN_Motor_ID_0x207, Motor_DJI_Control_Method_OMEGA);
    Motor_C620_Init(&fric_move.left_3508.motor, &hfdcan1, CAN_Motor_ID_0x201, Motor_DJI_Control_Method_OMEGA, Motor_DJI_Power_Limit_Status_DISABLE, 30.0f);
    fric_move.left_3508.motor.Gearbox_Rate = 1.0f;
    Motor_C620_Init(&fric_move.right_3508.motor, &hfdcan1, CAN_Motor_ID_0x202, Motor_DJI_Control_Method_OMEGA, Motor_DJI_Power_Limit_Status_DISABLE, 30.0f);
    fric_move.right_3508.motor.Gearbox_Rate = 1.0f;


    //拨弹盘PID初始化
    PID_Init(&fric_move.trigger_motor_dm_normal.Angle_PID, Trigger_MOTOR_Angle_PID_KP, Trigger_MOTOR_Angle_PID_KI,
                 Trigger_MOTOR_Angle_PID_KD, Trigger_MOTOR_Angle_PID_KF, Trigger_MOTOR_Angle_PID_MAX_IOUT,
                 Trigger_MOTOR_Angle_PID_MAX_OUT, 0.01f, Trigger_MOTOR_Angle_PID_DEAD_ZONE,
                 Trigger_MOTOR_Angle_I_Variable_Speed_A, Trigger_MOTOR_Angle_I_Variable_Speed_B,
                 Trigger_MOTOR_Angle_I_Separate_Threshold, PID_D_First_DISABLE);
    PID_Init(&fric_move.trigger_motor_dm_normal.Omega_PID, Trigger_MOTOR_Speed_PID_KP, Trigger_MOTOR_Speed_PID_KI,
             Trigger_MOTOR_Speed_PID_KD, Trigger_MOTOR_Speed_PID_KF, Trigger_MOTOR_Speed_PID_MAX_IOUT,
             Trigger_MOTOR_Speed_PID_MAX_OUT, 0.01f, Trigger_MOTOR_Speed_PID_DEAD_ZONE,
             Trigger_MOTOR_Speed_I_Variable_Speed_A, Trigger_MOTOR_Speed_I_Variable_Speed_B,
             Trigger_MOTOR_Speed_I_Separate_Threshold, PID_D_First_DISABLE);


    // PID_Init(&fric_move.trigger_motor.PID_Angle, Trigger_MOTOR_Angle_PID_KP, Trigger_MOTOR_Angle_PID_KI, Trigger_MOTOR_Angle_PID_KD, Trigger_MOTOR_Angle_PID_KF, Trigger_MOTOR_Angle_PID_MAX_IOUT, Trigger_MOTOR_Angle_PID_MAX_OUT, 0.01f, Trigger_MOTOR_Angle_PID_DEAD_ZONE, Trigger_MOTOR_Angle_I_Variable_Speed_A, Trigger_MOTOR_Angle_I_Variable_Speed_B, Trigger_MOTOR_Angle_I_Separate_Threshold, PID_D_First_DISABLE);
    // PID_Init(&fric_move.trigger_motor.PID_Omega, Trigger_MOTOR_Speed_PID_KP, Trigger_MOTOR_Speed_PID_KI, Trigger_MOTOR_Speed_PID_KD, Trigger_MOTOR_Speed_PID_KF, Trigger_MOTOR_Speed_PID_MAX_IOUT, Trigger_MOTOR_Speed_PID_MAX_OUT, 0.01f, Trigger_MOTOR_Speed_PID_DEAD_ZONE, Trigger_MOTOR_Speed_I_Variable_Speed_A, Trigger_MOTOR_Speed_I_Variable_Speed_B, Trigger_MOTOR_Speed_I_Separate_Threshold, PID_D_First_DISABLE);

    //左摩擦轮滤波器 PID初始化
    Filter_Fourier_Init(&fric_move.left_3508.Filter_Fourier_Omega, 0.0f, 0.0f, Filter_Fourier_Type_LOWPASS, 25.0f, 0.0f, 1000.0f);
    PID_Init(&fric_move.left_3508.motor.PID_Omega, Left_MOTOR_Speed_PID_KP, Left_MOTOR_Speed_PID_KI, Left_MOTOR_Speed_PID_KD, Left_MOTOR_Speed_PID_KF, Left_MOTOR_Speed_PID_MAX_IOUT, Left_MOTOR_Speed_PID_MAX_OUT, 0.01f, Left_MOTOR_Speed_PID_DEAD_ZONE, Left_MOTOR_Speed_I_Variable_Speed_A, Left_MOTOR_Speed_I_Variable_Speed_B, Left_MOTOR_Speed_I_Separate_Threshold, PID_D_First_DISABLE);

    //右摩擦轮滤波器 PID初始化
    Filter_Fourier_Init(&fric_move.right_3508.Filter_Fourier_Omega, 0.0f, 0.0f, Filter_Fourier_Type_LOWPASS, 25.0f, 0.0f, 1000.0f);
    PID_Init(&fric_move.right_3508.motor.PID_Omega, Right_MOTOR_Speed_PID_KP, Right_MOTOR_Speed_PID_KI, Right_MOTOR_Speed_PID_KD, Right_MOTOR_Speed_PID_KF, Right_MOTOR_Speed_PID_MAX_IOUT, Right_MOTOR_Speed_PID_MAX_OUT, 0.01f, Right_MOTOR_Speed_PID_DEAD_ZONE, Right_MOTOR_Speed_I_Variable_Speed_A, Right_MOTOR_Speed_I_Variable_Speed_B, Right_MOTOR_Speed_I_Separate_Threshold, PID_D_First_DISABLE);

    // Initialize left/right friction wheel velocity Super-Twisting SMC
    cSMC_Init(&left_fric_smc, (SwitchFunc)fric_tune.switch_func, fric_tune.sigmoid_a);
    cSMC_SetParamVelSuperTwisting(&left_fric_smc,
                                  fric_tune.J, fric_tune.K, fric_tune.k1, fric_tune.k2,
                                  fric_tune.u_max, 0.0f);
    cSMC_Init(&right_fric_smc, (SwitchFunc)fric_tune.switch_func, fric_tune.sigmoid_a);
    cSMC_SetParamVelSuperTwisting(&right_fric_smc,
                                  fric_tune.J, fric_tune.K, fric_tune.k1, fric_tune.k2,
                                  fric_tune.u_max, 0.0f);

    // 数据指针获取
    fric_move.shoot_rc = get_remote_control_point();
    fric_move.fric_vt13_ctrl = get_VT13_rc_control_point();
    // 获取视觉控制指针
    fric_move.shoot_vision_control = get_vision_shoot_point();
    trigger_motor.blocking_angle_set = 0;
    // 滤波初始化
    const static fp32 fric_1_order_filter[1] = {0.1666666667f};
    const static fp32 fric_2_order_filter[1] = {0.1666666667f};
    first_order_filter_init(&fric_move.fric1_cmd_slow_set_speed, SHOOT_CONTROL_TIME, fric_1_order_filter);
    first_order_filter_init(&fric_move.fric2_cmd_slow_set_speed, SHOOT_CONTROL_TIME, fric_2_order_filter);

    //初始化卡弹状态为不卡弹
    trigger_motor.stuck_state = UNSTUCK;
    fric_move.trigger_motor_mode = TRIGGER_OMEGA;
    // 初始化卡弹时间为0
    trigger_motor.stuck_time = 0;
    // 初始化卡弹回拨时间为0
    trigger_motor.reverse_time = 0;
    Shoot_Feedback_Update();
}

static void  Shoot_Mode_Change_Transit(void)
{
    if (last_shoot_mode != shoot_mode)
    {
        //模式发生切换,pid清除
        stm32_step_shoot_pid_clear();
        cSMC_Clear(&left_fric_smc);
        cSMC_Clear(&right_fric_smc);
        fric_move.trigger_motor_dm_normal.Target_Omega = 0.0f;
        fric_move.trigger_motor_dm_normal.Target_Angle = fric_move.trigger_motor_dm_normal.Rx_Data.Now_Angle;
        PID_Set_Integral_Error(&fric_move.trigger_motor_dm_normal.Omega_PID,0.0f);
        PID_Set_Integral_Error(&fric_move.trigger_motor_dm_normal.Angle_PID,0.0f);
        // Motor_DM_Normal_CAN_Send_Enable(&fric_move.trigger_motor_dm_normal);
        // osDelay(1);
    }
    if (shoot_mode == SHOOT_STOP)
    {
        cSMC_Clear(&left_fric_smc);
        cSMC_Clear(&right_fric_smc);
        fric_move.trigger_motor_dm_normal.Target_Omega = 0.0f;
        fric_move.trigger_motor_dm_normal.Target_Angle = fric_move.trigger_motor_dm_normal.Rx_Data.Now_Angle;
        PID_Set_Integral_Error(&fric_move.trigger_motor_dm_normal.Omega_PID,0.0f);
        PID_Set_Integral_Error(&fric_move.trigger_motor_dm_normal.Angle_PID,0.0f);
        // Motor_DM_Normal_CAN_Send_Disable(&fric_move.trigger_motor_dm_normal);
        // osDelay(1);
    }
    // if(toe_is_error(DBUS_TOE))
    // {
    //     stm32_step_shoot_pid_clear();
    // }
}
/*							卡弹判断函数
**				利用标志位通过时间进行状态判断
*/
static void trigger_motor_turn_back(void)
{
    float motor_error = Math_Modulus_Normalization(
        fric_move.trigger_motor_dm_normal.Target_Angle - fric_move.trigger_motor_dm_normal.Rx_Data.Now_Angle, 2 * PI);
    //根据电流值、角度和时间判断是否卡弹
    if(fabsf(fric_move.trigger_motor_dm_normal.Control_Torque) > 6.0f )
        // (motor_error > 0.0f && motor_error >= 4 * PI / BULLET_Number))
    {
        fric_move.stuck_time ++;
        if(fric_move.stuck_time > 400)
        {
            PID_Set_Integral_Error(&fric_move.trigger_motor_dm_normal.Omega_PID,0.0f);
            fric_move.stuck_state = STUCK;
            fric_move.stuck_time = 0;
        }
    }
    else
    {
        fric_move.stuck_time = 0;
    }
    //卡弹回拨时间
    if(fric_move.stuck_state == STUCK)
    {
        fric_move.reverse_time ++;
        if(fric_move.reverse_time > 1000)
        {
            fric_move.reverse_time = 0;
            fric_move.stuck_state = UNSTUCK;
        }
    }


}

/**
 * @brief          射击数据更新
 * @param[in]      void
 * @retval         void
 */
static void Shoot_Feedback_Update(void)
{
    uint8_t i;
    // 滤波????>拨弹轮
    static fp32 speed_fliter_1 = 0.0f;
    static fp32 speed_fliter_2 = 0.0f;
    static fp32 speed_fliter_3 = 0.0f;
    static const fp32 fliter_num[3] = {1.725709860247969f, -0.75594777109163436f, 0.030237910843665373f};
    speed_fliter_1 = speed_fliter_2;
    speed_fliter_2 = speed_fliter_3;
    speed_fliter_3 = speed_fliter_2 * fliter_num[0] + speed_fliter_1 * fliter_num[1] + (trigger_motor.shoot_motor_measure->speed_rpm * Motor_RMP_TO_SPEED) * fliter_num[2];
    trigger_motor.speed = speed_fliter_3;
    // 电机圈数重置， 因为输出轴旋转一圈， 电机轴旋转 36圈，将电机轴数据处理成输出轴数据，用于控制输出轴角度
    if (trigger_motor.shoot_motor_measure->ecd - trigger_motor.shoot_motor_measure->last_ecd > Half_ecd_range)
    {
        trigger_motor.ecd_count--;
    }
    else if (trigger_motor.shoot_motor_measure->ecd - trigger_motor.shoot_motor_measure->last_ecd < -Half_ecd_range)
    {
        trigger_motor.ecd_count++;
    }
    if (trigger_motor.ecd_count == FULL_COUNT)
    {
        trigger_motor.ecd_count = -(FULL_COUNT - 1);
    }
    else if (trigger_motor.ecd_count == -FULL_COUNT)
    {
        trigger_motor.ecd_count = FULL_COUNT - 1;
    }
    // 计算输出轴角度
    trigger_motor.angle = (trigger_motor.ecd_count * ecd_range + trigger_motor.shoot_motor_measure->ecd) * Motor_ECD_TO_ANGLE;
    // 摩擦轮??>速度处理
    for (i = 0; i < 2; i++)
    {
        fric_move.motor_fric[i].speed = 0.000415809748903494517209f * fric_move.motor_fric[i].fric_motor_measure->speed_rpm;
    }
    fric_move.power_heat_limit_max = robot_state.shooter_heat_limit - 35;

    static uint16_t mod = 0;


    if (fric_move.fric_vt13_ctrl->mouse_left == 1 || fric_move.fric_vt13_ctrl->wheel > 0.01f)
    {
        mod++;
    }
    else
    {
        mod = 0;
    }
    if (mod >= 181)
    {
        fric_move.shoot_flag = 1;
        fric_move.flag1 = 0;
    }
    else if (mod > 3 && mod <= 180)
    {
        fric_move.shoot_flag = 2;
    }
    else
    {
        fric_move.shoot_flag = 0;
    }
    if (mod >= 10000)
    {
        mod = 181;
    }
    fric_move.mod = mod;

}

static void shoot_set_control_mode(fric_move_t *fric_set_control)
{
    static uint8_t last_r = 0, now_r = 0;
    static bool_t shoot_rc_flag = false, auto_shoot = false;
    now_r = (fric_move.fric_vt13_ctrl->key & KEY_PRESSED_OFFSET_R) != 0 ? 1 : 0;
    if (last_r == 0 && now_r == 1)
    {
        shoot_rc_flag = !shoot_rc_flag;
    }
    if (fric_move.fric_vt13_ctrl->mouse_right != 0)
    {
        auto_shoot = true;
    }
    else
    {
        auto_shoot = false;
    }
    fric_move.auto_shoot = auto_shoot;
    // 根据遥控器开关设置发射控制模式
     if (switch_is_down(fric_set_control->shoot_rc->RC.sw[3])
         &&switch_is_down(fric_set_control->shoot_rc->RC.sw[1])
         &&switch_is_down(fric_set_control->shoot_rc->RC.sw[2])
         &&switch_is_down(fric_set_control->shoot_rc->RC.sw[4])
        ||switch_is_down(fric_set_control->shoot_rc->RC.sw[3])
        &&switch_is_down(fric_set_control->shoot_rc->RC.sw[1])
        &&switch_is_down(fric_set_control->shoot_rc->RC.sw[2])
        &&switch_is_up(fric_set_control->shoot_rc->RC.sw[4])||
        switch_is_down(fric_set_control->shoot_rc->RC.sw[3])
        && switch_is_up(fric_set_control->shoot_rc->RC.sw[1])
        && switch_is_down(fric_set_control->shoot_rc->RC.sw[2])
        && switch_is_down(fric_set_control->shoot_rc->RC.sw[4])
        ) {
         if (can_comm.Rx_Data.through_flag != true){
             // 自动控制模式
             shoot_control_mode = SHOOT_AUTO_CONTROL;//SHOOT_AUTO_CONTROL;
         }
         else {

             shoot_control_mode = SHOOT_STOP_CONTROL;
         }
     }
    else if (switch_is_up(fric_set_control->shoot_rc->RC.sw[3]))
    {
        // 停止
        shoot_rc_flag = false;
        shoot_control_mode = SHOOT_STOP_CONTROL;
    }
    else if (switch_is_mid(fric_set_control->shoot_rc->RC.sw[3])
        && switch_is_down(fric_set_control->shoot_rc->RC.sw[1])
        && switch_is_up(fric_set_control->shoot_rc->RC.sw[2])
        && switch_is_up(fric_set_control->shoot_rc->RC.sw[4])
        && shoot_rc_flag == true
        || switch_is_down(fric_set_control->shoot_rc->RC.sw[3])
        && switch_is_down(fric_set_control->shoot_rc->RC.sw[1])
        && switch_is_up(fric_set_control->shoot_rc->RC.sw[2])
        && switch_is_up(fric_set_control->shoot_rc->RC.sw[4])
       )
    {
        // 遥控器控制模式
        shoot_control_mode = SHOOT_RC_CONTROL;
    }
    // else if (toe_is_error(DBUS_TOE))
    // {
    //     // 遥控器报错处理
    //     shoot_control_mode = SHOOT_STOP_CONTROL;
    // }
    else
    {
        shoot_rc_flag = false;
        shoot_control_mode = SHOOT_STOP_CONTROL;
    }
    last_r = now_r;
}

/**
 * @brief          射击模式设置
 * @param[in]      void
 * @retval         返回无
 */
uint8_t mode1 = 0;

static void Shoot_Set_Mode(void)
{
    //设置发射控制模式
    shoot_set_control_mode(&fric_move);
    //保留上次射击模式
    last_shoot_mode = shoot_mode;

    //更新当前射击模式
    static uint8_t shoot_flag = 0;
    if (fric_move.fric_vt13_ctrl->mouse_left == 1)
    {
        shoot_flag = 1;
    }
    else
    {
        shoot_flag = 0;
    }
    //判断当前枪口热量是否即将到达最大值
    if (fric_move.power_heat_limit_max - power_heat_data.shooter_17mm_1_heat >= GUARD_MAX_ALLOW_MUZZLE_HEAT_ERR0R)
    {
        if (fric_move.power_heat_limit_max - power_heat_data.shooter_17mm_1_heat <= GUARD_MAX_ALLOW_MUZZLE_HEAT_ERR0R
            * 2)
        {
            fric_move.power_heat_flag = 1;
        }
        else
        {
            fric_move.power_heat_flag = 0;
        }
        // 根据控制模式设置发射模式
        if (shoot_control_mode == SHOOT_AUTO_CONTROL)
        {
            if (fric_move.shoot_vision_control->shoot_command == SHOOT_ATTACK)
            {
                // 设置发射模式，开摩擦轮，拨弹盘
                shoot_mode = SHOOT_BULLET_AUTO;
                // shoot_mode = SHOOT_BULLET_SINGLE_AUTO;
            }
            else if (fric_move.shoot_vision_control->shoot_command == SHOOT_SINGLE_ATTTACK)
            {
                //设置单发模式，开启
                shoot_mode = SHOOT_BULLET_SINGLE_AUTO;
            }
            else
            {
                // 其他状态摩擦轮一直开启
                // 设置准备发射模式，开摩擦轮
                shoot_mode = SHOOT_READY;
            }
        }
        else if (shoot_control_mode == SHOOT_RC_CONTROL)
        {
            // 此时哨兵为遥控器控制模式，射击手动
            shoot_mode = SHOOT_READY;
            // 控制发射
            if (fric_move.shoot_vision_control->shoot_command == SHOOT_ATTACK)
            {
                shoot_mode = SHOOT_READY;
                if (fric_move.shoot_rc->RC.rotory_sw[2] > 0.15f || shoot_flag == 1)
                {
                    shoot_mode = SHOOT_BULLET_AUTO;
                }
            }
            else if (shoot_flag == 1)
            {
                if (fric_move.shoot_flag == 1){
                    shoot_mode = SHOOT_BULLET_LEVEL_CTR;
                }
                else if (fric_move.shoot_flag == 2)
                {
                    shoot_mode = SHOOT_BULLET_SINGLE;
                }
            }
            else if (fric_move.shoot_rc->RC.rotory_sw[2] > 0.15f)
            {
                shoot_mode = SHOOT_BULLET_RC;
                // shoot_mode = SHOOT_BULLET_SINGLE;
            }
            // else if (fric_move.shoot_rc->RC.rotory_sw[1] > 0.1f)
            // {
            //     // shoot_mode = SHOOT_BULLET_SINGLE;
            // }
            else
            {
                // 其他状态摩擦轮一直开启
                // 设置准备发射模式，开摩擦轮
                shoot_mode = SHOOT_READY;
            }
        }
        else if (shoot_control_mode == SHOOT_STOP_CONTROL)
        {
            shoot_mode = SHOOT_STOP;
        }
        else
        {
            shoot_mode = SHOOT_STOP;
        }
    }
    else
    {
        //即将到达最大值，停止发射
        if (shoot_control_mode == SHOOT_AUTO_CONTROL)
        {
            //如果为自动控制模式则停止拨弹
            shoot_mode = SHOOT_BULLET_AUTO;//SHOOT_READY;
        }
        else if (shoot_control_mode == SHOOT_RC_CONTROL)
        {
            //如果为遥控器控制模式，则停止一切
            shoot_mode = SHOOT_BULLET_AUTO;//SHOOT_READY;
        }
        else if (shoot_control_mode == SHOOT_STOP_CONTROL)
        {
            shoot_mode = SHOOT_STOP;
        }
        else
        {
            shoot_mode = SHOOT_STOP;
        }
    }
}

/**
 *
 * @brief       遥控器控制，单发设置
 */
void Shoot_Single_Control(void)
{
    static uint16_t shoot_time = 0, no_shoot_time = 0;
    static bool time_flag = 0, shoot_flag = 0;

    if (fric_move.shoot_rc->RC.rotory_sw[1] > 0.4)
    {
        if (shoot_time > 50)
        {
            time_flag = 1;
        }
        if (time_flag == 0)
        {
            shoot_time++;
        }
        else
        {
            no_shoot_time = 0;
        }
    }
    else
    {
        if (no_shoot_time > 50)
        {
            time_flag = 0;
            shoot_flag = 1;
        }
        if (time_flag == 0)
        {
            shoot_time = 0;
        }
        else
        {
            no_shoot_time++;
        }
    }
    if (time_flag == 1)
    {
        // *yaw = PI / 4;
        if (shoot_flag == 1)
        {
            fric_move.Single_Shoot_flag = 1;
            shoot_flag = 0;
        }
    }
}

/**
 * @brief       设置所有电机控制模式
 * @param[in]   void
 * @retval      返回无
 */
void Shoot_set_all_motor_mode(void)
{
    last_trigger_motor_mode = trigger_motor_mode;
    if (shoot_mode == SHOOT_BULLET_AUTO)
    {
        //配置摩擦轮电机和拨弹盘电机转动
        fric_motor_mode = SHOOT_MOTOR_RUN;
        trigger_motor_mode = SHOOT_MOTOR_RUN_AUTO;
    }
    else if (shoot_mode == SHOOT_BULLET_RC)
    {
        //配置摩擦轮电机和拨弹盘电机转动
        fric_motor_mode = SHOOT_MOTOR_RUN;
        trigger_motor_mode = SHOOT_MOTOR_RUN;
    }
    else if (shoot_mode == SHOOT_BULLET_LEVEL_CTR)
    {
        //配置摩擦轮电机和拨弹盘电机转动
        fric_motor_mode = SHOOT_MOTOR_RUN;
        trigger_motor_mode = SHOOT_MOTOR_LEVEL_CTR;
    }
    else if (shoot_mode == SHOOT_BULLET_SINGLE)
    {
        //配置摩擦轮电机转动和拨弹单发
        fric_motor_mode = SHOOT_MOTOR_RUN;
        trigger_motor_mode = SHOOT_MOTOR_SINGLE_RUN;
    }
    else if (shoot_mode == SHOOT_READY)
    {
        // 配置摩擦轮电机转动，拨弹盘电机不转
        fric_motor_mode = SHOOT_MOTOR_RUN;
        trigger_motor_mode = SHOOT_MOTOR_STOP;
    }
    else if (shoot_mode == SHOOT_BULLET_SINGLE_AUTO)
    {
        //配置摩擦轮电机转动和拨弹单发
        fric_motor_mode = SHOOT_MOTOR_RUN;
        trigger_motor_mode = SHOOT_MOTOR_SINGLE_RUN;
    }
    else if (shoot_mode == SHOOT_STOP)
    {
        //配置摩擦轮电机和拨弹盘电机停转
        fric_motor_mode = SHOOT_MOTOR_STOP;
        trigger_motor_mode = SHOOT_MOTOR_STOP;
    }

    if (fric_move.stuck_state == STUCK)
    {
        trigger_motor_mode = SHOOT_MOTOR_STUCK_BACK;
    }
    fric_move.trigger_motor_control_mode = trigger_motor_mode;
}

/**
 *
 * @brief       设置射击控制量
 * @param[in]   void
 * @retval      返回无
 */
void Shoot_set_control(void)
{
    //控制模式分配
    Shoot_set_all_motor_mode();

    //根据电机模式配置电机转动速度
    switch (fric_motor_mode)
    {
        case SHOOT_MOTOR_RUN:
            //配置电机转动
            fric = FRIC_MOTOR_RUN_SPEED;
            break;
        case SHOOT_MOTOR_STOP:
            //配置电机停转
            fric = FRIC_MOTOR_STOP_SPEED;
            break;
    }

    switch (trigger_motor_mode)
    {
        case SHOOT_MOTOR_RUN:
            if (fric_move.power_heat_flag == 1)
            {
                fric_move.trigger_motor_mode = TRIGGER_OMEGA;
                fric_move.trigger_motor_dm_normal.Target_Omega = fric_move.shoot_rc->RC.rotory_sw[2] * Trigger_Speed /
                    2.0f;
                // fric_move.trigger_motor.Target_Omega = 25;
            }
            else
            {
                fric_move.trigger_motor_mode = TRIGGER_OMEGA;
                // fric_move.trigger_motor.Target_Omega = 25;
                fric_move.trigger_motor_dm_normal.Target_Omega = fric_move.shoot_rc->RC.rotory_sw[2] * Trigger_Speed;
            }
            break;
        case SHOOT_MOTOR_LEVEL_CTR:
            fric_move.trigger_motor_dm_normal.Target_Omega = Shoot_Set_freq(true);
            break;
        case SHOOT_MOTOR_RUN_AUTO:
            if (fric_move.power_heat_flag == 1)
            {
                fric_move.trigger_motor_mode = TRIGGER_OMEGA;
                fric_move.trigger_motor_dm_normal.Target_Omega = fric_move.shoot_vision_control->shoot_freq / 2.0f;
            }
            else
            {
                fric_move.trigger_motor_mode = TRIGGER_OMEGA;
                fric_move.trigger_motor_dm_normal.Target_Omega = fric_move.shoot_vision_control->shoot_freq;
            }
            break;
        case SHOOT_MOTOR_SINGLE_RUN:
            fric_move.aa++;
            if (fric_move.shoot_flag == 2 && fric_move.last_shoot_flag != fric_move.shoot_flag)
            {
                fric_move.flag1 = 1;
                fric_move.last_shoot_flag = fric_move.shoot_flag;
                fric_move.trigger_motor_mode = TRIGGER_ANGLE;
                fric_move.trigger_motor_dm_normal.Target_Angle = fric_move.trigger_motor_dm_normal.Target_Angle + 2 * PI /
                    BULLET_Number;
            }
            else
            {
                fric_move.last_shoot_flag = fric_move.shoot_flag;
            }
            break;
            // Shoot_Single_Control();
            // if (fric_move.power_heat_flag == 1)
            // {
            //     Shoot_Single_Set(fric_move.shoot_rc->RC.rotory_sw[2] * Trigger_Speed / 2.0f, &fric_move);
            // }
            // else
            // {
            //     Shoot_Single_Set(fric_move.shoot_rc->RC.rotory_sw[2] * Trigger_Speed, &fric_move);
            // }
            // if (fric_move.Single_Shoot_flag == 1)
            // {
            //     fric_move.trigger_motor_mode = TRIGGER_ANGLE;
            //     fric_move.trigger_motor_dm_normal.Target_Angle = fric_move.trigger_motor_dm_normal.Target_Angle + 2 * PI /
            //         BULLET_Number;
            //
            //     fric_move.Single_Shoot_flag = 0;
            // }
            // break;
        case SHOOT_MOTOR_SINGLE_RUN_AUTO:
            if (fric_move.power_heat_flag == 1)
            {
                Shoot_Single_Set(fric_move.shoot_vision_control->shoot_freq / 2.0f, &fric_move);
            }
            else
            {
                Shoot_Single_Set(fric_move.shoot_vision_control->shoot_freq, &fric_move);
            }
            if (fric_move.Single_Shoot_flag == 1)
            {
                fric_move.trigger_motor_mode = TRIGGER_ANGLE;
                fric_move.trigger_motor_dm_normal.Target_Angle = fric_move.trigger_motor_dm_normal.Target_Angle + 4 * PI / 3 /
                    BULLET_Number;

                fric_move.Single_Shoot_flag = 0;
            }
            break;
        case SHOOT_MOTOR_STUCK_BACK:
            fric_move.trigger_motor_mode = TRIGGER_ANGLE;
            fric_move.trigger_motor_dm_normal.Target_Angle = fric_move.trigger_motor_dm_normal.Rx_Data.Now_Angle - PI / BULLET_Number;
            break;
        case SHOOT_MOTOR_STOP:
            Shoot_Set_freq(false);
            fric_move.trigger_motor_mode = TRIGGER_OMEGA;
            fric_move.trigger_motor_dm_normal.Target_Omega = 0.0f;
            fric_move.trigger_motor_dm_normal.Control_Torque = 0.0f;
            fric_move.last_shoot_flag = 0;
            break;
    }
    float motor_error = fric_move.trigger_motor_dm_normal.Target_Angle - fric_move.trigger_motor_dm_normal.Rx_Data.Now_Angle;
    if (motor_error > 0.0f && motor_error > 4 * PI / BULLET_Number)
    {
        fric_move.trigger_motor_dm_normal.Target_Angle = fric_move.trigger_motor_dm_normal.Rx_Data.Now_Angle + 4 * PI / BULLET_Number;
    }
    else if (motor_error > 2 * PI / BULLET_Number && motor_error < 0.0f)
    {
        fric_move.trigger_motor_dm_normal.Target_Angle = fric_move.trigger_motor_dm_normal.Rx_Data.Now_Angle - 2 * PI / BULLET_Number;
    }
    // fric_move.last_shoot_flag = fric_move.shoot_flag;
}

/**
 * @brief          拨弹轮循环
 * @param[in]      void
 * @retval         返回无
 */
void Shoot_Control_Loop(void)
{

    // pid计算
    fric_control_loop(&fric_move);        // 摩擦轮控制
    // trigger_control_loop(&trigger_motor); // 拨弹盘控制

    //发弹停止

    trigger_motor_turn_back(); //判断是否卡弹

    //卡弹回拨
    if(fric_move.stuck_state == STUCK)
    {
        // fric_move.trigger_motor_dm_normal.Motor_DM_Control_Method = Motor_DM_Control_Method_ANGLE;
        trigger_control_loop(&trigger_motor); // 拨弹盘控制

    }
    else
    {
        // fric_move.trigger_motor_dm_normal.Motor_DM_Control_Method = Motor_DM_Control_Method_OMEGA;
        trigger_control_loop(&trigger_motor); // 拨弹盘控制
    }

}

/**
 * @brief  摩擦轮控制循环
 */
static void fric_control_loop(fric_move_t *fric_move_control_loop)
{
    fric_move_control_loop->left_3508.motor.Target_Omega = fric;
    fric_move_control_loop->right_3508.motor.Target_Omega = -fric;

    if (fric_move_control_loop->left_3508.motor.CAN_Motor_Status == CAN_Motor_Status_ENABLE &&
        fric_move_control_loop->right_3508.motor.CAN_Motor_Status == CAN_Motor_Status_ENABLE)
    {
        // Fallback to original PID:
        // Shoot_Motor_DJI_C620_TIM_Calculate_PeriodElapsedCallback(&fric_move.left_3508);
        // Shoot_Motor_DJI_C620_TIM_Calculate_PeriodElapsedCallback(&fric_move.right_3508);

        fric_tune_sync();

        // Left friction wheel
        if (fabsf(fric_move_control_loop->left_3508.motor.Target_Omega) < 1e-3f &&
            fabsf(fric_move_control_loop->left_3508.motor.Rx_Data.Now_Omega) < 5.0f)
        {
            cSMC_Clear(&left_fric_smc);
            fric_move_control_loop->left_3508.motor.Target_Current = 0.0f;
        }
        else
        {
            cSMC_ErrorUpdateVelocity(&left_fric_smc,
                                     fric_move_control_loop->left_3508.motor.Target_Omega,
                                     fric_move_control_loop->left_3508.motor.Rx_Data.Now_Omega);
            fric_move_control_loop->left_3508.motor.Target_Current = cSMC_SmcCalculate(&left_fric_smc);
        }
        Math_Constrain(&fric_move_control_loop->left_3508.motor.Target_Current,
                       -fric_tune.current_limit,
                       fric_tune.current_limit);
        fric_move_control_loop->left_3508.motor.Out =
            fric_move_control_loop->left_3508.motor.Target_Current * C620_Current_To_Out;
        Motor_C620_Output(&fric_move_control_loop->left_3508.motor);

        // Right friction wheel
        if (fabsf(fric_move_control_loop->right_3508.motor.Target_Omega) < 1e-3f &&
            fabsf(fric_move_control_loop->right_3508.motor.Rx_Data.Now_Omega) < 5.0f)
        {
            cSMC_Clear(&right_fric_smc);
            fric_move_control_loop->right_3508.motor.Target_Current = 0.0f;
        }
        else
        {
            cSMC_ErrorUpdateVelocity(&right_fric_smc,
                                     fric_move_control_loop->right_3508.motor.Target_Omega,
                                     fric_move_control_loop->right_3508.motor.Rx_Data.Now_Omega);
            fric_move_control_loop->right_3508.motor.Target_Current = cSMC_SmcCalculate(&right_fric_smc);
        }
        Math_Constrain(&fric_move_control_loop->right_3508.motor.Target_Current,
                       -fric_tune.current_limit,
                       fric_tune.current_limit);
        fric_move_control_loop->right_3508.motor.Out =
            fric_move_control_loop->right_3508.motor.Target_Current * C620_Current_To_Out;
        Motor_C620_Output(&fric_move_control_loop->right_3508.motor);
    }
    else
    {
        cSMC_Clear(&left_fric_smc);
        cSMC_Clear(&right_fric_smc);
        fric_move_control_loop->left_3508.motor.Out = 0.0f;
        fric_move_control_loop->right_3508.motor.Out = 0.0f;
        Motor_C620_Output(&fric_move_control_loop->left_3508.motor);
        Motor_C620_Output(&fric_move_control_loop->right_3508.motor);
    }
}


static void trigger_control_loop(Shoot_Motor_t* trigger_move_control_loop)
{
    fric_move.trigger_motor_dm_normal.Angle_PID.Target = fric_move.trigger_motor_dm_normal.Target_Angle;
    fric_move.trigger_motor_dm_normal.Angle_PID.Now = fric_move.trigger_motor_dm_normal.Rx_Data.Now_Angle;
    PID_TIM_Adjust_PeriodElapsedCallback(&fric_move.trigger_motor_dm_normal.Angle_PID);

    if (fric_move.trigger_motor_mode == TRIGGER_ANGLE)
    {
        fric_move.trigger_motor_dm_normal.enable_flag = true;
        fric_move.trigger_motor_dm_normal.Omega_PID.Target = fric_move.trigger_motor_dm_normal.Angle_PID.Out;
    }
    else if (fric_move.trigger_motor_mode == TRIGGER_OMEGA)
    {
        fric_move.trigger_motor_dm_normal.enable_flag = true;
        fric_move.trigger_motor_dm_normal.Omega_PID.Target = fric_move.trigger_motor_dm_normal.Target_Omega;
    }
    else
    {
        fric_move.trigger_motor_dm_normal.Omega_PID.Target = 0.0f;
    }
    fric_move.trigger_motor_dm_normal.Omega_PID.Now = fric_move.trigger_motor_dm_normal.Rx_Data.Now_Omega;
    PID_TIM_Adjust_PeriodElapsedCallback(&fric_move.trigger_motor_dm_normal.Omega_PID);

    if (trigger_motor_mode == SHOOT_MOTOR_STOP)
    {
        fric_move.trigger_motor_dm_normal.Control_Torque = 0.0f;
        fric_move.trigger_motor_dm_normal.enable_flag = false;
        // Motor_DM_Normal_CAN_Send_Disable(&fric_move.trigger_motor_dm_normal);
        // fric_move.trigger_motor_dm_normal.enable_flag = false;
    }
    else
    {
        fric_move.trigger_motor_dm_normal.Control_Torque = fric_move.trigger_motor_dm_normal.Omega_PID.Out;
    }
    if (shoot_mode == SHOOT_STOP)
    {
        fric_move.trigger_motor_dm_normal.Control_Torque = 0.0f;
    }

    Motor_DM_Normal_TIM_Send_PeriodElapsedCallback(&fric_move.trigger_motor_dm_normal);
}


//射击控制视觉
bool_t shoot_control_vision_task(void)
{
    // if (shoot_mode == SHOOT_INIT || shoot_control_mode == SHOOT_INIT || toe_is_error(DBUS_TOE))
    // {
    //     //射击初始化模式，遥控器无信号，停止运行
    //     return 0;
    // }
    if (shoot_mode == SHOOT_INIT || shoot_control_mode == SHOOT_INIT)
    {
        //射击初始化模式，遥控器无信号，停止运行
        return 0;
    }
    else
    {
        return 1;
    }
}

void Shoot_Keep_Alive(void)
{
    static uint32_t Counter_KeepAlive = 0;
    if (Counter_KeepAlive++ > 100)
    {
        Motor_C620_TIM_Alive_PeriodElapsedCallback(&fric_move.left_3508.motor);
        Motor_C620_TIM_Alive_PeriodElapsedCallback(&fric_move.right_3508.motor);
        Motor_DM_Normal_TIM_Alive_PeriodElapsedCallback(&fric_move.trigger_motor_dm_normal);
    }

    if(fric_move.left_3508.motor.CAN_Motor_Status != CAN_Motor_Status_ENABLE)
    {
        Motor_Status[11] = 0;
    }
    else
    {
        Motor_Status[11] = 1;
    }

    if(fric_move.right_3508.motor.CAN_Motor_Status != CAN_Motor_Status_ENABLE)
    {
        Motor_Status[12] = 0;
    }
    else
    {
        Motor_Status[12] = 1;
    }
}

// 单弹射击设置
void Shoot_Single_Set(float frequency, fric_move_t *fric_Single)
{
    int16_t dt;
    if (frequency > 0.0f)
    {
        dt = 1000 / frequency;
        uint32_t Now_Time = HAL_GetTick();
        if (Now_Time - fric_Single->Last_Single_Shoot_Time >= dt)
        {
            fric_Single->Last_Single_Shoot_Time = Now_Time;
            fric_Single->Single_Shoot_flag = 1;
        }
    }
}

float Shoot_Set_freq(bool shoot_flag)
{
    static uint32_t shoot_time = 0, ShootTime = 0;
    float cooling_value = (float)(robot_state.shooter_cooling_value);
    float heat = (float)(robot_state.shooter_heat_limit - power_heat_data.shooter_17mm_1_heat);
    float d = 10.0f;
    static float shoot_speed = 0.0f, target_speed = 0.0f;
    if(shoot_time == 0){
        /*方案二：根据热量上限和冷却决定射击策略，计算得当射击时间为m（热量上限）+1*a（冷却速率）时基本可以抹除冷却优先和爆发优的差距，即两者各级对应射速相近
                 当k增大时，差距射击频率差距主要体现在低等级（爆发高，冷却低），等级越高影响越小。爆发模式下各等级射频更加均匀且持续时间更长，
                 冷却模式正好相反，低等级射频低，高等级射频高且持续时间短，可灵活选择m+k*a*/
        ShootTime = (heat + 2 * cooling_value) * 10;
        Math_Constrain(&ShootTime,0,10000);
        //分级射速
        if(heat < 60){
            shoot_speed = (10 * heat - cooling_value - 3 * d) / (d * (ShootTime / 100.0f)) + cooling_value / d;
        }
        else{
            shoot_speed = (10 * heat - cooling_value - 5 * d) / (d * (ShootTime / 100.0f)) + cooling_value / d;
        }
    }
    else if(0 < shoot_time && shoot_time < ShootTime){
        target_speed = shoot_speed * 2 * PI / BULLET_Number;
        Math_Constrain(&target_speed,0.0f,17.0f);
    }
    else{
        target_speed = (cooling_value / d - 0.5f) * 2 * PI / BULLET_Number;
        Math_Constrain(&target_speed,0.0f,17.0f);
    }
    if(shoot_time < ShootTime)
    {
        shoot_time++;
    }
    else if (shoot_time == ShootTime && shoot_flag == true)
    {
        if (power_heat_data.shooter_17mm_1_heat / robot_state.shooter_heat_limit < 0.55f)
        {
            shoot_time = 0;
        }
    }
    return target_speed;
}

shoot_control_mode_e get_shoot_control_mode(void)
{
    return shoot_control_mode;
}

shoot_mode_e get_shoot_mode(void)
{
    return shoot_mode;
}

trigger_motor_mode_e get_trigger_motor_mode(void)
{
    return trigger_motor_mode;
}
