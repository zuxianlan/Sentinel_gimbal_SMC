/**
 * @file shoot_task.h
 * @author yuanluochen
 * @brief �ڱ�������������Ӿ�����ָ��͵���
 * @version 0.1
 * @date 2023-05-11
 *
 * @copyright Copyright (c) 2023
 *
 */
#ifndef SHOOT_TASK_H
#define SHOOT_TASK_H


#include "struct_typedef.h"
#include "CAN_receive.h"
#include "gimbal_task.h"
#include "remote_control.h"
#include "user_lib.h"
#include "vision_task.h"
#include "shoot_motor.h"

//���ң��������Ħ����ͨ��
#define SHOOT_MODE_CHANNEL 1
//���ң�������Ʋ�����ͨ��
#define SHOOT_TRIGGER_CHANNEL 1
//���ң��������������Ʒ�ʽ��ͨ��
#define SHOOT_CONTROL_CHANNEL 1

//����������ʱʱ�� 1ms
#define SHOOT_TASK_DELAY_TIME 1

// ��������ʱ��ת�� ��ת����
#define SHOOT_TASK_S_TO_MS(x) ((int32_t)((x * 1p000.0f) / (SHOOT_TASK_DELAY_TIME)))

//�����������ʱ�䣬����Ϊ��λ 20 s
#define SHOOT_TASK_MAX_INIT_TIME 10

//Ħ���ֵ��ת��
#define FRIC_MOTOR_RUN_SPEED 630 //590 //630
//Ħ���ֵ��ֹͣת��
#define FRIC_MOTOR_STOP_SPEED 0

/* Friction wheel velocity controller select: FRIC_CTRL_PID or FRIC_CTRL_SMC */
#define FRIC_CTRL_PID  0
#define FRIC_CTRL_SMC  1
#define FRIC_CTRL_MODE FRIC_CTRL_SMC

//�����̵��ת��
#define TRIGGER_MOTOR_RUN_SPEED 12.0
#define TRIGGER_MOTOR_FRUN_SPEED -10.0
//�����̵��ͣת
#define TRIGGER_MOTOR_STOP_SPEED 0

#define GIMBAL_ModeChannel  1

#define SHOOT_CONTROL_TIME  0.02

#define RC_S_LONG_TIME 2000

#define PRESS_LONG_TIME 400

#define SHOOT_ON_KEYBOARD KEY_PRESSED_OFFSET_Q
#define SHOOT_OFF_KEYBOARD KEY_PRESSED_OFFSET_E


#define MAX_SPEED 15.0f //-12.0f
#define MID_SPEED 12.0f //-12.0f
#define MIN_SPEED 10.0f //-12.0f
#define Trigger_Speed (7.0f) //-30.0f

#define Motor_RMP_TO_SPEED 0.00290888208665721596153948461415f
#define Motor_ECD_TO_ANGLE 0.000021305288720633905968306772076277f
#define FULL_COUNT 18

#define Half_ecd_range 395  //395  7796
#define ecd_range 8191

//�ڱ���������
#define GUARD_MAX_MUZZLE_HEAT 240

//�ڱ�ǹ�������������ֵ����������
#define GUARD_MAX_ALLOW_MUZZLE_HEAT_ERR0R 10

//��������
#define STUCK_CURRENT 7000
//����ʱ��
#define STUCK_TIME 800
//�ز�ʱ��
#define REVERSE_TIME 110

//����������
#define BULLET_Number 10

#define Trigger_MOTOR_Angle_PID_KP 25.0f
#define Trigger_MOTOR_Angle_PID_KI 0.0f
#define Trigger_MOTOR_Angle_PID_KD 0.0f
#define Trigger_MOTOR_Angle_PID_KF 0.0f
#define Trigger_MOTOR_Angle_PID_MAX_IOUT (2.0f * PI)
#define Trigger_MOTOR_Angle_PID_MAX_OUT (2.0f * PI)
#define Trigger_MOTOR_Angle_PID_DEAD_ZONE 0.0f
#define Trigger_MOTOR_Angle_I_Variable_Speed_A 0.0f
#define Trigger_MOTOR_Angle_I_Variable_Speed_B 0.0f
#define Trigger_MOTOR_Angle_I_Separate_Threshold 0.0f

#define Trigger_MOTOR_Speed_PID_KP 0.8f
#define Trigger_MOTOR_Speed_PID_KI 0.10f
#define Trigger_MOTOR_Speed_PID_KD 0.01f
#define Trigger_MOTOR_Speed_PID_KF 0.5f
#define Trigger_MOTOR_Speed_PID_MAX_IOUT 10.0f
#define Trigger_MOTOR_Speed_PID_MAX_OUT 10.0f
#define Trigger_MOTOR_Speed_PID_DEAD_ZONE 0.0f
#define Trigger_MOTOR_Speed_I_Variable_Speed_A 0.0f
#define Trigger_MOTOR_Speed_I_Variable_Speed_B 0.0f
#define Trigger_MOTOR_Speed_I_Separate_Threshold 0.0f

// #define Trigger_MOTOR_Angle_PID_KP 50.0f
// #define Trigger_MOTOR_Angle_PID_KI 0.0f
// #define Trigger_MOTOR_Angle_PID_KD 0.0f
// #define Trigger_MOTOR_Angle_PID_KF 0.0f
// #define Trigger_MOTOR_Angle_PID_MAX_IOUT (2.0f * PI)
// #define Trigger_MOTOR_Angle_PID_MAX_OUT (2.0f * PI)
// #define Trigger_MOTOR_Angle_PID_DEAD_ZONE 0.0f
// #define Trigger_MOTOR_Angle_I_Variable_Speed_A 0.0f
// #define Trigger_MOTOR_Angle_I_Variable_Speed_B 0.0f
// #define Trigger_MOTOR_Angle_I_Separate_Threshold 0.0f
//
// #define Trigger_MOTOR_Speed_PID_KP 4.4f
// #define Trigger_MOTOR_Speed_PID_KI 2.0f
// #define Trigger_MOTOR_Speed_PID_KD 0.0f
// #define Trigger_MOTOR_Speed_PID_KF 0.0f
// #define Trigger_MOTOR_Speed_PID_MAX_IOUT 10.0f
// #define Trigger_MOTOR_Speed_PID_MAX_OUT 10.0f
// #define Trigger_MOTOR_Speed_PID_DEAD_ZONE 0.0f
// #define Trigger_MOTOR_Speed_I_Variable_Speed_A 0.0f
// #define Trigger_MOTOR_Speed_I_Variable_Speed_B 0.0f
// #define Trigger_MOTOR_Speed_I_Separate_Threshold 0.0f
// #define Left_MOTOR_Speed_PID_KP 0.3f
// #define Left_MOTOR_Speed_PID_KI 0.0f
// #define Left_MOTOR_Speed_PID_KD 0.01f
// #define Left_MOTOR_Speed_PID_KF 0.0f
// #define Left_MOTOR_Speed_PID_MAX_IOUT 20.0f
// #define Left_MOTOR_Speed_PID_MAX_OUT 20.0f
// #define Left_MOTOR_Speed_PID_DEAD_ZONE 0.0f
// #define Left_MOTOR_Speed_I_Variable_Speed_A 0.0f
// #define Left_MOTOR_Speed_I_Variable_Speed_B 0.0f
// #define Left_MOTOR_Speed_I_Separate_Threshold 0.0f
//
// #define Right_MOTOR_Speed_PID_KP 0.3f
// #define Right_MOTOR_Speed_PID_KI 0.0f
// #define Right_MOTOR_Speed_PID_KD 0.01f
// #define Right_MOTOR_Speed_PID_KF 0.0f
// #define Right_MOTOR_Speed_PID_MAX_IOUT 20.0f
// #define Right_MOTOR_Speed_PID_MAX_OUT 20.0f
// #define Right_MOTOR_Speed_PID_DEAD_ZONE 0.0f
// #define Right_MOTOR_Speed_I_Variable_Speed_A 0.0f
// #define Right_MOTOR_Speed_I_Variable_Speed_B 0.0f
// #define Right_MOTOR_Speed_I_Separate_Threshold 0.0f

#define Left_MOTOR_Speed_PID_KP 0.4f
#define Left_MOTOR_Speed_PID_KI 0.0f
#define Left_MOTOR_Speed_PID_KD 0.01f
#define Left_MOTOR_Speed_PID_KF 0.0f
#define Left_MOTOR_Speed_PID_MAX_IOUT 20.0f
#define Left_MOTOR_Speed_PID_MAX_OUT 20.0f
#define Left_MOTOR_Speed_PID_DEAD_ZONE 0.0f
#define Left_MOTOR_Speed_I_Variable_Speed_A 0.0f
#define Left_MOTOR_Speed_I_Variable_Speed_B 0.0f
#define Left_MOTOR_Speed_I_Separate_Threshold 0.0f

#define Right_MOTOR_Speed_PID_KP 0.4f
#define Right_MOTOR_Speed_PID_KI 0.0f
#define Right_MOTOR_Speed_PID_KD 0.01f
#define Right_MOTOR_Speed_PID_KF 0.0f
#define Right_MOTOR_Speed_PID_MAX_IOUT 20.0f
#define Right_MOTOR_Speed_PID_MAX_OUT 20.0f
#define Right_MOTOR_Speed_PID_DEAD_ZONE 0.0f
#define Right_MOTOR_Speed_I_Variable_Speed_A 0.0f
#define Right_MOTOR_Speed_I_Variable_Speed_B 0.0f
#define Right_MOTOR_Speed_I_Separate_Threshold 0.0f

typedef enum
{
    SHOOT_STOP = 0,
    SHOOT_READY,
    SHOOT_FREADY,
    SHOOT_BULLET_AUTO,
    SHOOT_BULLET_SINGLE_AUTO,
    SHOOT_BULLET_RC,
    SHOOT_BULLET_LEVEL_CTR,
    SHOOT_BULLET_SINGLE,
    SHOOT_DONE,
    SHOOT_INIT, //��ʼ��ģʽ
} shoot_mode_e;

//�������ģʽ
typedef enum
{
    SHOOT_MOTOR_RUN,  // �������
    SHOOT_MOTOR_LEVEL_CTR,
    SHOOT_MOTOR_RUN_AUTO,
    SHOOT_MOTOR_SINGLE_RUN,
    SHOOT_MOTOR_SINGLE_RUN_AUTO,
    SHOOT_MOTOR_STUCK_BACK,
    SHOOT_MOTOR_STOP, // ���ֹͣ

} shoot_motor_control_mode_e;


typedef enum
{
    SHOOT_AUTO_CONTROL,    //�Զ�����ģʽ
    SHOOT_RC_CONTROL,      //ң��������ģʽ
    SHOOT_INIT_CONTROL,    //��ʼ������ģʽ
    SHOOT_STOP_CONTROL,    //ֹͣ����ģʽ
}shoot_control_mode_e;

// ����״̬
typedef enum
{
    STUCK,   // ����
    UNSTUCK, // ������
} stuck_state_e;

typedef struct
{
    //PID�ṹ��

    //PidTypeDef motor_pid;

    const motor_measure_t *shoot_motor_measure;
    fp32 speed;
    fp32 speed_set;
    fp32 angle;
    int8_t ecd_count;
    fp32 set_angle;
    int16_t given_current;

    bool_t press_l;
    bool_t press_r;
    bool_t last_press_l;
    bool_t last_press_r;
    uint16_t press_l_time;
    uint16_t press_r_time;
    uint16_t rc_s_time;

    uint32_t run_time;
    uint32_t cmd_time;
    int16_t move_flag;
    int16_t move_flag_ONE;
    bool_t key;
    int16_t BulletShootCnt;
    int16_t last_butter_count;
    fp32 shoot_CAN_Set_Current;
    fp32 blocking_angle_set;
    fp32 blocking_angle_current;
    int8_t blocking_ecd_count;

    stuck_state_e stuck_state; // ����״̬
    fp32 stuck_time;           // ����ʱ��
    fp32 reverse_time;         // �����ز�ʱ��

    uint16_t heat;
    uint16_t bulletspeed;


} Shoot_Motor_t;

typedef struct
{
    const motor_measure_t *fric_motor_measure;
    fp32 accel;
    fp32 speed;
    fp32 speed_set;
    int16_t give_current;
    uint16_t rc_key_time;
} fric_Motor_t;

//΢������״̬
typedef enum
{
    PRESS = GPIO_PIN_RESET,   // ����
    RELEASE = GPIO_PIN_SET, // �ɿ�
} micro_switch_state_e;

//��ʼ��״̬
typedef enum
{
    SHOOT_INIT_FINISH,   // ��ʼ�����
    SHOOT_INIT_UNFINISH, // ��ʼ��δ���
} shoot_init_state_e;

//�������Ʒ�ʽ
typedef enum
{
    TRIGGER_OMEGA = 0,
    TRIGGER_ANGLE,
}trigger_motor_mode_e;

typedef struct
{
    Motor_DM_1_To_4 trigger_motor_dm_1_to_4;
    Motor_DM_Normal trigger_motor_dm_normal;
    Motor_C610 trigger_motor;
    Shoot_Motor_DJI_C620 left_3508;
    Shoot_Motor_DJI_C620 right_3508;

    const RC_ctrl_t *shoot_rc;            // ң����
    // VT13ң����ָ��
    const VT13_RC_True_t *fric_vt13_ctrl;
    const shoot_vision_control_t *shoot_vision_control; // �Ӿ�����ָ��

    trigger_motor_mode_e trigger_motor_mode;
    shoot_mode_e fric_mode;               // ����ģʽ
    shoot_mode_e last_fric_mode;          // ��һ�εķ���ģʽ
    fric_Motor_t motor_fric[2];           // ����Ħ����

    first_order_filter_type_t fric1_cmd_slow_set_speed; // Ħ����һ�׵�ͨ
    first_order_filter_type_t fric2_cmd_slow_set_speed; // Ħ����һ�׵�ͨ

    fp32 angle[2];
    int16_t ecd_count[2];
    int16_t given_current[2];
    fp32 set_angle[2];
    fp32 speed[2];
    fp32 speed_set[2];
    fp32 current_set[2];
    bool_t move_flag;

    fp32 min_speed;
    fp32 max_speed;
    int flag[2];
    int laster_add;

    uint8_t shoot_flag;  //������־λ
    uint8_t last_shoot_flag;
    uint8_t flag1;

    stuck_state_e stuck_state; // ����״̬
    fp32 stuck_time;           // ����ʱ��
    fp32 reverse_time;         // �����ز�ʱ��
    uint32_t Last_Single_Shoot_Time;
    shoot_motor_control_mode_e trigger_motor_control_mode;

    uint8_t power_heat_flag;

    uint16_t power_heat_limit_max;

    bool_t Single_Shoot_flag;
    bool_t auto_shoot;
     uint32_t aa;
    uint16_t mod;
} fric_move_t;

typedef struct
{
    uint8_t switch_func;       /* 0=SAT, 1=SIGMOID, 2=SIGN */
    float J;                   /* Equivalent inertia (with 1/Kt scaling) */
    float K;                   /* Linear reaching gain */
    float k1;                  /* Super-Twisting first gain (|s|^(1/2) term) */
    float k2;                  /* Super-Twisting integral gain */
    float sigmoid_a;           /* Sigmoid slope */
    float u_max;               /* SMC internal output limit (A) */
    float current_limit;       /* Final current limit (A) */
} fric_tune_t;

//��������Ӿ�����
bool_t shoot_control_vision_task(void);
void Shoot_set_control(void);
void Shoot_Single_Set(float frequency, fric_move_t *fric_Single);
shoot_control_mode_e get_shoot_control_mode(void);
shoot_mode_e get_shoot_mode(void);
trigger_motor_mode_e get_trigger_motor_mode(void);

extern fric_move_t fric_move;
extern fric_tune_t fric_tune;
#endif
