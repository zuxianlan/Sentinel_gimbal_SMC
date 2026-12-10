/**
 * @file vision_task.c
 * @author yuanluochen
 * @brief 解析视觉数据包，处理视觉观测数据，预测装甲板位置，以及计算弹道轨迹，进行弹道补偿
 * @version 0.1
 * @date 2023-03-11
 *
 * @copyright Copyright (c) 2023
 *
 */

#include "vision_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "shoot_task.h"
#include "CRC8_CRC16.h"
#include "usbd_cdc_if.h"
#include "arm_math.h"
#include "gimbal_behaviour.h"
#include "gimbal_task.h"
#include "referee.h"


// 视觉任务初始化
static void vision_task_init(vision_control_t* init);

// 视觉任务数据更新
static void vision_task_feedback_update(vision_control_t* update);

// 设置目标装甲板颜色
static void vision_set_target_armor_color(vision_control_t* set_detect_color, uint8_t cur_robot_id);

// 判断是否识别到目标
static void vision_judge_appear_target(vision_control_t* judge_appear_target);

// 处理上位机数据,计算弹道的空间落点，并反解空间绝对角
static void vision_data_process(vision_control_t* vision_data);

// 配置发送数据包
static void set_vision_send_packet(vision_control_t* set_send_packet);


// 初始化弹道解算的参数
static void solve_trajectory_param_init(solve_trajectory_t* solve_trajectory, fp32 k1, fp32 init_flight_time,
                                        fp32 time_bias, fp32 z_static, fp32 distance_static, fp32 pitch_static);

// 计算弹道落点 -- 单方向空间阻力模型
static float calc_bullet_drop(solve_trajectory_t* solve_trajectory, float x, float bullet_speed, float theta);

// 计算弹道落点 -- 完全空气阻力模型
static float calc_bullet_drop_in_complete_air(solve_trajectory_t* solve_trajectory, float x, float bullet_speed,
                                              float theta);

// 计算弹道落点 -- RK4
static float calc_bullet_drop_in_RK4(solve_trajectory_t* solve_trajectory, float x, float z, float bullet_speed,
                                     float theta);

// 二维平面弹道模型，计算pitch轴的高度
static float calc_target_position_pitch_angle(solve_trajectory_t* solve_trajectory, fp32 x, fp32 z, fp32 x_offset,
                                              fp32 z_offset, fp32 theta_offset, int mode);

//更新弹速，并估计当前弹速
static void update_bullet_speed(bullet_speed_t* bullet_speed, fp32 cur_bullet_speed);

//判断发弹
static void vision_shoot_judge(vision_control_t* shoot_judge);

// 获取接收数据包指针
static vision_receive_t* get_vision_receive_point(void);

static void vision_Task_init(vision_ctr_t* vision_control);
static void vision_task_update(vision_ctr_t* vision_control);
static void vision_send_packet_update(vision_ctr_t* vision_control);
static void vision_send_packet(vision_ctr_t* vision_control);
static void vision_data_update(vision_ctr_t* vision_ctr);

static void vision_Task_SP_init(vision_ctr_SP_t* vision_control);
static void vision_task_SP_update(vision_ctr_SP_t* vision_control);
static void vision_send_SP_packet_update(vision_ctr_SP_t* vision_control);
static void vision_send_SP_packet(vision_ctr_SP_t* vision_control);
static void vision_SP_data_update(vision_ctr_SP_t* vision_ctr);

// 视觉任务结构体
vision_control_t vision_control = {0};
// 视觉接收结构体
vision_receive_t vision_receive = {0};

// // FYT视觉任务结构体
// vision_ctr_t vision_ctr = {0};
//SP视觉任务结构体
vision_ctr_SP_t vision_ctr_SP = {0};

vision_navigation_rxfifo_t navigation_rxfifo = {0};

uint16_t error_count_time = 0;

void Vision_Task(void const* pvParameters)
{
    // 延时等待，等待上位机发送数据成功
    vTaskDelay(VISION_TASK_INIT_TIME);
    // 视觉任务初始化
    vision_task_init(&vision_control);

    // 系统延时
    vTaskDelay(VISION_CONTROL_TIME_MS);

    while (1)
    {
        //君码

        // // 更新数据---这里面有弹速要人工加弹速变量
        // vision_task_feedback_update(&vision_control);
        // // 设置目标装甲板颜色--人工加自身机器人id
        // vision_set_target_armor_color(&vision_control, robot_state.robot_id);
        // // 判断是否识别到目标
        // vision_judge_appear_target(&vision_control);
        // // 处理上位机数据,计算弹道的空间落点，并反解空间绝对角,并设置控制命令
        // vision_data_process(&vision_control);
        // // 配置发送数据包
        // set_vision_send_packet(&vision_control);
        // // 发送数据包
        // send_packet(&vision_control);
        //---------------------------------------------------------------------------------------------//
        //FYT码
        // // 视觉任务初始化
        // vision_Task_init(&vision_ctr);
        // // 更新视觉结构体
        // vision_task_update(&vision_ctr);
        // // 更新发送数据包
        // vision_send_packet_update(&vision_ctr);
        // // 发送数据包
        // vision_send_packet(&vision_ctr);
        // // 更新接口数据
        // vision_data_update(&vision_ctr);
        //SP码
        vision_Task_SP_init(&vision_ctr_SP);
        // 更新视觉结构体
        vision_task_SP_update(&vision_ctr_SP);
        // 更新发送数据包
        vision_send_SP_packet_update(&vision_ctr_SP);
        // 发送数据包
        vision_send_SP_packet(&vision_ctr_SP);
        // 更新接口数据
        vision_SP_data_update(&vision_ctr_SP);
        // 系统延时
        vTaskDelay(VISION_CONTROL_TIME_MS);
    }
}

static void vision_Task_SP_init(vision_ctr_SP_t* vision_control)
{
    // 获取陀螺仪绝对角指针
    vision_control->vision_angle_point = get_INS_point();
    //  获取裁判系统id
    vision_control->id = robot_state.robot_id;
}

static void vision_task_SP_update(vision_ctr_SP_t* vision_control)
{
    // 更新裁判们系统id
    vision_control->id = robot_state.robot_id;
    // 判断识别颜色
    if (vision_control->id < ROBOT_RED_AND_BLUE_DIVIDE_VALUE)
    {
        vision_control->detect_armor_color = BLUE;
    }
    else
    {
        vision_control->detect_armor_color = RED;
    }
    error_count_time++;
    if (error_count_time >= 1000)
    {
        // memset(&navigation_rxfifo, 0, sizeof(navigation_rxfifo));
        // memset(&vision_ctr, 0, sizeof(vision_ctr));
        // vision_ctr.Rx_data.distance = -1;
        // vision_ctr.Rx_data_Origin.distance = -1;
    }
    if (error_count_time >= 10000)
    {
        error_count_time = 1001;
    }
}

static void vision_send_SP_packet(vision_ctr_SP_t* vision_control)
{
    vision_send_SP_packet_t* tmp_buff = (vision_send_SP_packet_t*)vision_control->tx_buf;

    memcpy(tmp_buff->head, vision_control->vision_send_packet.head, 2);
    tmp_buff->mode = vision_control->vision_send_packet.mode;
    memcpy(tmp_buff->q, vision_control->vision_send_packet.q, 16);
    tmp_buff->pitch = vision_control->vision_send_packet.pitch;
    tmp_buff->yaw = vision_control->vision_send_packet.yaw;
    tmp_buff->yaw_vel = vision_control->vision_send_packet.yaw_vel;
    tmp_buff->pitch = vision_control->vision_send_packet.pitch;
    tmp_buff->pitch_vel = vision_control->vision_send_packet.pitch_vel;
    tmp_buff->bullet_speed = vision_control->vision_send_packet.bullet_speed;
    tmp_buff->bullet_count = vision_control->vision_send_packet.bullet_count;
    tmp_buff->aim_color = vision_control->vision_send_packet.aim_color;
    tmp_buff->crc16 = vision_control->vision_send_packet.crc16;

    CDC_Transmit_HS(vision_control->tx_buf, sizeof(vision_send_SP_packet_t));
}

static void vision_SP_data_update(vision_ctr_SP_t* vision_ctr)
{
    vision_control.gimbal_vision_control.gimbal_pitch = vision_ctr->Rx_data.pitch;
    vision_control.gimbal_vision_control.gimbal_yaw = vision_ctr->Rx_data.yaw;
    vision_control.gimbal_vision_control.gimbal_yaw_vel = vision_ctr->Rx_data.yaw_vel;
    vision_control.gimbal_vision_control.gimbal_pitch_vel = vision_ctr->Rx_data.pitch_vel;
    vision_control.gimbal_vision_control.gimbal_yaw_acc = vision_ctr->Rx_data.yaw_acc;
    vision_control.gimbal_vision_control.gimbal_pitch_acc = vision_ctr->Rx_data.pitch_acc;
    // if(can_speed.Rx_Data.game_progress != 4 && vision_ctr_SP.Rx_data.mode == 2)
    // {
    //     vision_ctr_SP.Rx_data.mode = 1;
    // }
    if (vision_ctr->Rx_data.mode == 2)
    {
        vision_control.shoot_vision_control.shoot_command = SHOOT_ATTACK;
        //vision_control.shoot_vision_control.shoot_freq = 4.0f;
         vision_control.shoot_vision_control.shoot_freq = 2.0f;
        if (vision_control.vision_freq_queue.len < 750)
        {
            Queue_input(&vision_control.vision_freq_queue, 1);
            vision_control.shoot_vision_control.shoot_freq_est += 1.0f / 750.0f;
        }
        else
        {
            uint8_t Data = Queue_pop(&vision_control.vision_freq_queue);
            vision_control.shoot_vision_control.shoot_freq_est -= (float)Data / 750.0f;
            Queue_input(&vision_control.vision_freq_queue, 1);
            vision_control.shoot_vision_control.shoot_freq_est += 1.0f / 750.0f;
        }
    }
    else
    {
        vision_control.shoot_vision_control.shoot_command = SHOOT_STOP_ATTACK;
        vision_control.shoot_vision_control.shoot_freq = 0.0f;
        if (vision_control.vision_freq_queue.len < 750)
        {
            Queue_input(&vision_control.vision_freq_queue, 0);
        }
        else
        {
            uint8_t Data = Queue_pop(&vision_control.vision_freq_queue);
            vision_control.shoot_vision_control.shoot_freq_est -= (float)Data / 750.0f;
            Queue_input(&vision_control.vision_freq_queue, 0);
        }
    }

}

static void vision_send_SP_packet_update(vision_ctr_SP_t* vision_control)
{
    // 更新发送上位机数据
    vision_control->vision_send_packet.head[0] = 'S';
    vision_control->vision_send_packet.head[1] = 'P';
    vision_control->vision_send_packet.mode = 1;
    // memcpy(vision_control->vision_send_packet.q, vision_control->vision_angle_point->q, 16);
    const float* q_raw = vision_control->vision_angle_point->q;
    vision_control->vision_send_packet.q[0] =  q_raw[0];
    vision_control->vision_send_packet.q[1] = q_raw[1];
    vision_control->vision_send_packet.q[2] =  q_raw[2];
    vision_control->vision_send_packet.q[3] =  q_raw[3];
    vision_control->vision_send_packet.pitch = gimbal_control.gimbal_INS_point->Pitch;
    vision_control->vision_send_packet.yaw = gimbal_control.gimbal_INS_point->Yaw;
    vision_control->vision_send_packet.pitch_vel = vision_control->vision_angle_point->Gyro[1];
    vision_control->vision_send_packet.yaw_vel = vision_control->vision_angle_point->Gyro[2];
    vision_control->vision_send_packet.bullet_speed = shoot_data.initial_speed;
    if (vision_control->vision_send_packet.bullet_speed < 21)
    {
        vision_control->vision_send_packet.bullet_speed = 24;
    }
    vision_control->vision_send_packet.bullet_count = 0;//can_speed.Rx_Data.projectile_allowance;
    vision_control->vision_send_packet.aim_color = vision_control->detect_armor_color;
    //vision_control->vision_send_packet.relative_angle = gimbal_control.gimbal_second_yaw_GM6020.relative_angle;

    vision_control->vision_send_packet.crc16 = Verify_CRC_16((uint8_t *) &vision_control->vision_send_packet, sizeof(vision_send_SP_packet_t)-2);
}


void vision_receive_SP_packet(vision_ctr_SP_t* vision_control, uint8_t* buf, uint32_t len)
{
    vision_receive_SP_packet_t* tmp_buff = (vision_receive_SP_packet_t*)buf;

    // if (Verify_CRC_16((uint8_t *) tmp_buff, sizeof(vision_receive_SP_packet_t) - 2) != tmp_buff->crc16)
    //     {
    //         return;
    //     }

    vision_control->Rx_data.head[0] = tmp_buff->head[0];
    vision_control->Rx_data.head[1] = tmp_buff->head[1];
    vision_control->Rx_data.mode = tmp_buff->mode;
    vision_control->Rx_data.pitch = tmp_buff->pitch;
    vision_control->Rx_data.pitch_vel = tmp_buff->pitch_vel;
    vision_control->Rx_data.pitch_acc = tmp_buff->pitch_acc;
    vision_control->Rx_data.yaw = tmp_buff->yaw;
    vision_control->Rx_data.yaw_vel = tmp_buff->yaw_vel;
    vision_control->Rx_data.yaw_acc = tmp_buff->yaw_acc;
    vision_control->Rx_data.distance = tmp_buff->distance;
    vision_control->Rx_data.aim_number = tmp_buff->aim_number;
    vision_control->Rx_data.go_behind = tmp_buff->go_behind;


    vision_control->Rx_data_Origin.head[0] = tmp_buff->head[0];
    vision_control->Rx_data_Origin.head[1] = tmp_buff->head[1];
    vision_control->Rx_data_Origin.mode = tmp_buff->mode;
    vision_control->Rx_data_Origin.pitch = tmp_buff->pitch;
    vision_control->Rx_data_Origin.pitch_vel = tmp_buff->pitch_vel;
    vision_control->Rx_data_Origin.pitch_acc = tmp_buff->pitch_acc;
    vision_control->Rx_data_Origin.yaw = tmp_buff->yaw;
    vision_control->Rx_data_Origin.yaw_vel = tmp_buff->yaw_vel;
    vision_control->Rx_data_Origin.yaw_acc = tmp_buff->yaw_acc;
    vision_control->Rx_data_Origin.distance = tmp_buff->distance;
    vision_control->Rx_data_Origin.aim_number = tmp_buff->aim_number;
    vision_control->Rx_data_Origin.go_behind = tmp_buff->go_behind;

    //vision_control->Rx_data_Origin.crc16 = tmp_buff->crc16;
}

static void vision_Task_init(vision_ctr_t* vision_control)
{
    // 获取陀螺仪绝对角指针
    vision_control->vision_angle_point = get_INS_point();
    //  获取裁判系统id
    vision_control->id = robot_state.robot_id;
}


static void vision_task_update(vision_ctr_t* vision_control)
{
    // 更新裁判们系统id
    vision_control->id = robot_state.robot_id;
    // 判断识别颜色
    if (vision_control->id < ROBOT_RED_AND_BLUE_DIVIDE_VALUE)
    {
        vision_control->detect_armor_color = BLUE;
    }
    else
    {
        vision_control->detect_armor_color = RED;
    }
    error_count_time++;
    if (error_count_time >= 1000)
    {
        // memset(&navigation_rxfifo, 0, sizeof(navigation_rxfifo));
        // memset(&vision_ctr, 0, sizeof(vision_ctr));
        // vision_ctr.Rx_data.distance = -1;
        // vision_ctr.Rx_data_Origin.distance = -1;
    }
    if (error_count_time >= 10000)
    {
        error_count_time = 1001;
    }
    // if (fric_move.shoot_rc->RC.rotory_sw[2] > 0.1f)
    // {
    //     vision_ctr.Rx_data.check_flag = 1;
    // }
    // else
    // {
    //     vision_ctr.Rx_data.check_flag = 0;
    // }
}

static void vision_send_packet_update(vision_ctr_t* vision_control)
{
    // 更新发送上位机数据
    vision_control->vision_send_packet.header = 0xff;
    vision_control->vision_send_packet.mod = vision_control->detect_armor_color;
    vision_control->vision_send_packet.roll = 0;
    vision_control->vision_send_packet.pitch = -gimbal_control.gimbal_INS_point->Pitch;
    vision_control->vision_send_packet.yaw = gimbal_control.gimbal_INS_point->Yaw;

    // 待定暂且不使用
    if (can_speed.Rx_Data.Now_Velocity_X <= 10 && can_speed.Rx_Data.Now_Velocity_X >= -10 && can_speed.Rx_Data.
        Now_Velocity_Y <= 10 && can_speed.Rx_Data.Now_Velocity_Y >= -10)
    {
        if (vision_control->checksum == 1 || vision_control->checksum == 2)
        {
            vision_control->checksum = 2;
        }
        else
        {
            vision_control->checksum = 1;
        }
        // if (vision_control->checksum >= 10)
        // {
        //     vision_control->checksum=13;
        // }
        // else
        // {
        //     vision_control->checksum++;
        // }
    }
    else
    {
        vision_control->checksum = 0;
    }
    if (vision_control->checksum == 1)
    {
        vision_control->vision_send_packet.fill = 1;
    }
    else
    {
        vision_control->vision_send_packet.fill=0;
    }
    vision_control->last_checksum = vision_control->checksum;
    // vision_control->vision_send_packet.fill = 0;
    vision_control->vision_send_packet.ender = 0x0d;
}

void vision_receive_packet(vision_ctr_t* vision_control, uint8_t* buf, uint32_t len)
{
    vision_receive_packet_t* tmp_buff = (vision_receive_packet_t*)buf;

    vision_control->Rx_data.header = tmp_buff->header;
    vision_control->Rx_data.fire = tmp_buff->fire;
    vision_control->Rx_data.pitch = tmp_buff->pitch;
    vision_control->Rx_data.yaw = tmp_buff->yaw;
    vision_control->Rx_data.distance = tmp_buff->distance;
    vision_control->Rx_data.check_flag = tmp_buff->check_flag;

    vision_control->Rx_data_Origin.header = tmp_buff->header;
    vision_control->Rx_data_Origin.fire = tmp_buff->fire;
    vision_control->Rx_data_Origin.pitch = tmp_buff->pitch;
    vision_control->Rx_data_Origin.yaw = tmp_buff->yaw;
    vision_control->Rx_data_Origin.distance = tmp_buff->distance;
    vision_control->Rx_data_Origin.check_flag = tmp_buff->check_flag;
}

static void vision_send_packet(vision_ctr_t* vision_control)
{
    vision_send_packet_t* tmp_buff = (vision_send_packet_t*)vision_control->tx_buf;

    tmp_buff->header = vision_control->vision_send_packet.header;
    tmp_buff->mod = 1;//vision_control->vision_send_packet.mod;
    tmp_buff->roll = 0;
    tmp_buff->pitch = vision_control->vision_send_packet.pitch;
    tmp_buff->yaw = vision_control->vision_send_packet.yaw;
    tmp_buff->fill = vision_control->vision_send_packet.fill;
    tmp_buff->ender = vision_control->vision_send_packet.ender;

    CDC_Transmit_HS(vision_control->tx_buf, sizeof(vision_send_packet_t));
}

static void vision_data_update(vision_ctr_t* vision_ctr) {
    static float last_yaw = 0;
    static float last_pitch = 0;
    static float last_distance = 0;
    if (vision_ctr->Rx_data_Origin.distance == -1)
    {
        // vision_control.gimbal_vision_control.gimbal_yaw = last_yaw;
        // vision_control.gimbal_vision_control.gimbal_pitch = -last_pitch;
        vision_control.gimbal_vision_control.gimbal_yaw = vision_ctr->vision_angle_point->Yaw;
        vision_control.gimbal_vision_control.gimbal_pitch = vision_ctr->vision_angle_point->Pitch;
    }
    else
    {
        vision_control.gimbal_vision_control.gimbal_yaw = vision_ctr->Rx_data.yaw;
        vision_control.gimbal_vision_control.gimbal_pitch = -vision_ctr->Rx_data.pitch;
    }

    if (vision_ctr->Rx_data_Origin.distance != -1)
    {
        last_yaw = vision_ctr->Rx_data.yaw;
        last_pitch = -vision_ctr->Rx_data.pitch;
        last_distance = vision_ctr->Rx_data.distance;
        vision_ctr->count_no_dis = 0;
    }

    if (vision_ctr->Rx_data_Origin.distance == -1 && vision_ctr->count_no_dis <= 100)
    {
        vision_ctr->Rx_data.distance = last_distance;
        vision_ctr->count_no_dis++;
    }

    if (vision_ctr->Rx_data.fire == 1)
    {
        vision_control.shoot_vision_control.shoot_command = SHOOT_ATTACK;
        vision_control.shoot_vision_control.shoot_freq = 5.0f;
    }
    else
    {
        vision_control.shoot_vision_control.shoot_command = SHOOT_STOP_ATTACK;
        vision_control.shoot_vision_control.shoot_freq = 0.0f;
    }
}


static void vision_task_init(vision_control_t* init)
{
    // 获取陀螺仪绝对角指针
    init->vision_angle_point = get_INS_point();
    // 获取接收数据包指针
    init->vision_receive_point = get_vision_receive_point();

    //初始化发射模式为停止袭击
    init->shoot_vision_control.shoot_command = SHOOT_STOP_ATTACK;
    //初始化一些基本的弹道参数
    solve_trajectory_param_init(&init->solve_trajectory, AIR_K1, INIT_FILIGHT_TIME, TIME_MS_TO_S(TIME_BIAS), Z_STATIC,
                                DISTANCE_STATIC, PITCH_STATIC);
    //初始化弹速
    init->bullet_speed.est_bullet_speed = 0;
    memset(init->bullet_speed.bullet_speed, 0, sizeof(init->bullet_speed.bullet_speed[0]) * BULLET_SPEED_SIZE);
    //初始化视觉目标状态为未识别到目标
    init->vision_target_appear_state = TARGET_UNAPPEAR;
    //初始化distance为-1，即自瞄没瞄到
    // vision_ctr.Rx_data.distance = -1;
    //更新数据
    vision_task_feedback_update(init);
    Queue_Init(&init->vision_freq_queue, 750);
    memset(&vision_ctr_SP.vision_send_packet, 0, sizeof(vision_send_SP_packet_t));
}

static void vision_task_feedback_update(vision_control_t* update)
{
    //更新弹速--在这里加弹速变量
    // update_bullet_speed(&update->bullet_speed, shoot_data_t.bullet_speed);
    update->solve_trajectory.current_bullet_speed = update->bullet_speed.est_bullet_speed;
    //获取目标数据
    if (update->vision_receive_point->receive_state == UNLOADED)
    {
        //拷贝数据
        memcpy(&update->target_data, &update->vision_receive_point->receive_packet, sizeof(target_data_t));
        //接收数值状态置为已读取
        update->vision_receive_point->receive_state = LOADED;
    }
}

static void update_bullet_speed(bullet_speed_t* bullet_speed, fp32 cur_bullet_speed)
{
    static fp32 last_bullet_speed = 0;
    static int pos = -1;
    static int full_flag = 0;
    //添加弹速
    if (cur_bullet_speed != 0 && cur_bullet_speed != last_bullet_speed && cur_bullet_speed >= MIN_SET_BULLET_SPEED &&
        cur_bullet_speed <= MAX_SET_BULLET_SPEED)
    {
        pos = (pos + 1) % BULLET_SPEED_SIZE;
        bullet_speed->bullet_speed[pos] = cur_bullet_speed;
        last_bullet_speed = cur_bullet_speed;
    }
    //判断是否已满
    if (full_flag == 0 && pos == BULLET_SPEED_SIZE - 1)
    {
        full_flag = 1;
    }
    //估计弹速
    fp32 sum = 0;;
    for (int i = 0; (full_flag == 1 && i < BULLET_SPEED_SIZE) || (full_flag == 0 && i <= pos); i++)
    {
        sum += bullet_speed->bullet_speed[i];
    }
    if (pos >= 0)
    {
        bullet_speed->est_bullet_speed = sum / (full_flag == 1 ? BULLET_SPEED_SIZE : (pos + 1));
    }
    if (bullet_speed->est_bullet_speed == 0)
        bullet_speed->est_bullet_speed = BEGIN_SET_BULLET_SPEED;
}


static void vision_set_target_armor_color(vision_control_t* set_detect_color, uint8_t cur_robot_id)
{
    //设置目标颜色为目标颜色
    if (cur_robot_id < ROBOT_RED_AND_BLUE_DIVIDE_VALUE)
    {
        set_detect_color->detect_armor_color = BLUE;
    }
    else
    {
        set_detect_color->detect_armor_color = RED;
    }
}


static void vision_judge_appear_target(vision_control_t* judge_appear_target)
{
    //根据接收数据判断是否为识别到目标
    if (judge_appear_target->vision_receive_point->receive_packet.x == 0 && judge_appear_target->vision_receive_point->
        receive_packet.y == 0 && judge_appear_target->vision_receive_point->receive_packet.z == 0 && judge_appear_target
        ->vision_receive_point->receive_packet.yaw == 0 && judge_appear_target->vision_receive_point->receive_packet.vx
        == 0 && judge_appear_target->vision_receive_point->receive_packet.vy == 0 && judge_appear_target->
        vision_receive_point->receive_packet.vz == 0 && judge_appear_target->vision_receive_point->receive_packet.v_yaw
        == 0)
    {
        //未识别到目标
        judge_appear_target->vision_target_appear_state = TARGET_UNAPPEAR;
    }
    else
    {
        //识别到目标
        //更新当前时间
        judge_appear_target->vision_receive_point->current_time = TIME_MS_TO_S(HAL_GetTick());
        //判断当前时间是否距离上次接收的时间过长
        if (fabs(judge_appear_target->vision_receive_point->current_time - judge_appear_target->vision_receive_point->
            current_receive_time) > MAX_NOT_RECEIVE_DATA_TIME)
        {
            //判断为未识别目标
            judge_appear_target->vision_target_appear_state = TARGET_UNAPPEAR;
        }
        else
        {
            // 设置为识别到目标
            judge_appear_target->vision_target_appear_state = TARGET_APPEAR;
        }
    }
}


static void vision_data_process(vision_control_t* vision_data)
{
    //判断是否识别到目标
    if (vision_data->vision_target_appear_state == TARGET_APPEAR)
    {
        // 计算预测时间 = 上一次的子弹飞行时间 + 固有偏移时间
        vision_data->solve_trajectory.predict_time =
            vision_data->solve_trajectory.flight_time + vision_data->solve_trajectory.time_bias + vision_data->
            target_data.latency_time;
        // 中心坐标位置预测
        vector_t robot_center = {
            .x = vision_data->target_data.x + vision_data->solve_trajectory.predict_time * vision_data->target_data.vx,
            .y = vision_data->target_data.y + vision_data->solve_trajectory.predict_time * vision_data->target_data.vy,
            .z = vision_data->target_data.z + vision_data->solve_trajectory.predict_time * vision_data->target_data.vz
        };
        // 计算子弹到达目标时的yaw角度
        vision_data->solve_trajectory.target_yaw =
            vision_data->target_data.yaw + vision_data->target_data.v_yaw * vision_data->solve_trajectory.
            predict_time;
        // 赋值装甲板数量
        vision_data->solve_trajectory.armor_num = vision_data->target_data.armors_num;

        // 选择目标的数组编号
        uint8_t select_targrt_num = 0;
        fp32 r = 0;
        // 计算所有装甲板的位置
        for (int i = 0; i < vision_data->solve_trajectory.armor_num; i++)
        {
            if (vision_data->target_data.id == ARMOR_OUTPOST)
            {
                // 前哨站
                r = vision_data->target_data.r1;
            }
            else
            {
                // 由于装甲板距离机器人中心距离不同，但是一般两两对称，所以进行计算装甲板位置时，第0 2块用当前半径，第1 3块用上一次半径
                r = (i % 2 == 0) ? vision_data->target_data.r1 : vision_data->target_data.r2;
            }
            vision_data->solve_trajectory.all_target_position_point[i].yaw =
                vision_data->solve_trajectory.target_yaw + i * (
                    ALL_CIRCLE / vision_data->solve_trajectory.armor_num);
            vision_data->solve_trajectory.all_target_position_point[i].x = robot_center.x - r * cos(
                vision_data->solve_trajectory.
                             all_target_position_point[i].yaw);
            vision_data->solve_trajectory.all_target_position_point[i].y = robot_center.y - r * sin(
                vision_data->solve_trajectory.
                             all_target_position_point[i].yaw);
            vision_data->solve_trajectory.all_target_position_point[i].z = (i % 2 == 0)
                                                                               ? robot_center.z
                                                                               : robot_center.z + vision_data->
                                                                               target_data
                                                                               .dz;
        }

        // 选择与敌方机器人中心差值最小的目标,排序选择最小目标
        (vision_data->body_to_enemy_robot_yaw) = atan2(robot_center.y, robot_center.x); // 目标中心的yaw角
        fp32 yaw_error_min = fabs(
            (vision_data->body_to_enemy_robot_yaw) - vision_data->solve_trajectory.all_target_position_point[0].yaw);
        for (int i = 0; i < vision_data->solve_trajectory.armor_num; i++)
        {
            fp32 yaw_error_temp = fabsf(
                (vision_data->body_to_enemy_robot_yaw) - vision_data->solve_trajectory.all_target_position_point[i].
                yaw);
            if (yaw_error_temp <= yaw_error_min)
            {
                yaw_error_min = yaw_error_temp;
                select_targrt_num = i;
            }
        }

        // 根据速度方向选择下一块装甲板
        if (SELECT_ARMOR_DIR == 1 && fabs(vision_data->target_data.v_yaw) > SELECT_ARMOR_V_YAW_THRES)
        {
            fp32 distance = sqrt(pow(robot_center.x, 2) + pow(robot_center.y, 2));
            if (yaw_error_min > 0.5)
            {
                if (vision_data->target_data.v_yaw > SELECT_ARMOR_V_YAW_THRES)
                {
                    select_targrt_num += vision_data->solve_trajectory.armor_num - 1;
                }
                else if (vision_data->target_data.v_yaw < -SELECT_ARMOR_V_YAW_THRES)
                {
                    select_targrt_num += 1;
                }
                if (select_targrt_num >= vision_data->solve_trajectory.armor_num)
                {
                    select_targrt_num -= vision_data->solve_trajectory.armor_num;
                }
            }
        }
        // 将选择的装甲板数据，拷贝到云台瞄准向量
        vision_data->robot_gimbal_aim_vector.x = vision_data->solve_trajectory.all_target_position_point[
            select_targrt_num].x;
        vision_data->robot_gimbal_aim_vector.y = vision_data->solve_trajectory.all_target_position_point[
            select_targrt_num].y;
        vision_data->robot_gimbal_aim_vector.z = vision_data->solve_trajectory.all_target_position_point[
            select_targrt_num].z;

        if (vision_data->target_data.id == ARMOR_OUTPOST)
        {
            vision_data->robot_gimbal_aim_vector.r = vision_data->target_data.r1;
        }
        else
        {
            vision_data->robot_gimbal_aim_vector.r = (select_targrt_num % 2 == 0)
                                                         ? vision_data->target_data.r1
                                                         : vision_data->target_data.r2;
        }
        // 计算机器人pitch轴与yaw轴角度
        // 瞄准装甲板对应的角度
        vision_data->aim_armor_angle.gimbal_pitch = calc_target_position_pitch_angle(
            &vision_data->solve_trajectory,
            sqrt(pow(vision_data->robot_gimbal_aim_vector.x, 2) + pow(vision_data->robot_gimbal_aim_vector.y, 2)),
            vision_data->robot_gimbal_aim_vector.z, vision_data->solve_trajectory.distance_static,
            vision_data->solve_trajectory.z_static, vision_data->solve_trajectory.pitch_static, 1);
        vision_data->aim_armor_angle.gimbal_yaw = atan2(vision_data->robot_gimbal_aim_vector.y,
                                                        vision_data->robot_gimbal_aim_vector.x);

        // if(vision_data->aim_armor_angle.gimbal_pitch >= 0.5f)
        // {
        //     vision_data->aim_armor_angle.gimbal_pitch = 0.5f;
        // }
        // else if(vision_data->aim_armor_angle.gimbal_pitch <= -0.31f)
        // {
        //     vision_data->aim_armor_angle.gimbal_pitch = -0.31f;
        // }

        // 根据瞄准目标是否为前哨站选择pitch轴角度计算方法
        if ( /*vision_data->target_data.id == ARMOR_OUTPOST ||*/
            AUTO_GIMBAL_YAW_MODE == 1 && fabs(vision_data->target_data.v_yaw) > 1.0f || AUTO_GIMBAL_YAW_MODE == 0 &&
            fabs(vision_data->target_data.v_yaw) > 5.0f)
        {
            if (fabs(vision_data->target_data.v_yaw) > 8.0f)
            {
                vision_data->gimbal_vision_control.gimbal_pitch = calc_target_position_pitch_angle(
                    &vision_data->solve_trajectory,
                    sqrt(pow(robot_center.x, 2) + pow(robot_center.y, 2)) - vision_data->robot_gimbal_aim_vector.r,
                    robot_center.z + (vision_data->target_data.dz / 2), vision_data->solve_trajectory.distance_static,
                    vision_data->solve_trajectory.z_static, vision_data->solve_trajectory.pitch_static, 1);
                vision_data->aim_armor_angle.gimbal_pitch = vision_data->gimbal_vision_control.gimbal_pitch;
            }
            else
            {
                vision_data->gimbal_vision_control.gimbal_pitch = calc_target_position_pitch_angle(
                    &vision_data->solve_trajectory,
                    sqrt(pow(robot_center.x, 2) + pow(robot_center.y, 2)) - vision_data->robot_gimbal_aim_vector.r,
                    robot_center.z, vision_data->solve_trajectory.distance_static,
                    vision_data->solve_trajectory.z_static, vision_data->solve_trajectory.pitch_static, 1);
            }
        }
        else
        {
            vision_data->gimbal_vision_control.gimbal_pitch = vision_data->aim_armor_angle.gimbal_pitch;
        }
        //当为瞄准机器人中心模式且转速大于一定值或者敌方机器人转速过快时->瞄准敌方机器人中心
        if (AUTO_GIMBAL_YAW_MODE == 1 && fabs(vision_data->target_data.v_yaw) > 1.0f || AUTO_GIMBAL_YAW_MODE == 0 &&
            fabs(vision_data->target_data.v_yaw) > 5.0f)
        {
            vision_data->gimbal_vision_control.gimbal_yaw = vision_data->body_to_enemy_robot_yaw;
            if (fabs(vision_data->target_data.v_yaw) > 8.0f)
            {
                vision_data->aim_armor_angle.gimbal_yaw = vision_data->gimbal_vision_control.gimbal_yaw;
            }
        }
        else
        {
            vision_data->gimbal_vision_control.gimbal_yaw = vision_data->aim_armor_angle.gimbal_yaw;
        }
        //动态跟踪前馈
        //正交向量
        fp32 x_temp = -robot_center.y;
        fp32 y_temp = robot_center.x;
        //向量单位化
        x_temp = x_temp / sqrt(pow(x_temp, 2) + pow(y_temp, 2));
        y_temp = y_temp / sqrt(pow(x_temp, 2) + pow(y_temp, 2));
        //线速度转角速度
        vision_data->gimbal_vision_control.feed_forward_omega =
            (x_temp * vision_data->target_data.vx + y_temp * vision_data->target_data.vy) / sqrt(
                pow(x_temp, 2) + pow(y_temp, 2));
    }
    //判断击打
    vision_shoot_judge(vision_data);
}

/**
 * @brief 根据距离 观测器是否收敛 位置是否正 瞄准位置误差判断是否击打
 *
 * @param shoot_judge 视觉结构体
 */
static void vision_shoot_judge(vision_control_t* shoot_judge)
{
    //判断是否识别
    if (shoot_judge->vision_target_appear_state == TARGET_APPEAR)
    {
        fp32 allow_attack_error_yaw = 0;
        fp32 allow_attack_error_pitch = 0;
        fp32 target_distance = sqrt(
            pow(shoot_judge->robot_gimbal_aim_vector.x, 2) + pow(shoot_judge->robot_gimbal_aim_vector.y, 2));
        // 判断目标距离是否过于远
        if (target_distance <= ALLOW_ATTACK_DISTANCE)
        {
            // 判断观测器是否收敛
            if (shoot_judge->target_data.p < ALLOE_ATTACK_P)
            {
                // 根据敌方机器人半径和当前瞄准位置判断是否过偏
                fp32 diff_yaw_angle = fabs(shoot_judge->body_to_enemy_robot_yaw - shoot_judge->vision_angle_point->Yaw);
                if (diff_yaw_angle >= PI)
                    diff_yaw_angle -= PI;
                if (diff_yaw_angle <= fabs(atan2(shoot_judge->target_data.r1 - 0.1f, target_distance)) || shoot_judge->
                    target_data.v_yaw < 0.5)
                {
                    // 根据装甲板大小和距离判断允许发弹误差角
                    // allow_attack_error_pitch = atan2f((ARMOR_HIGH - 0.02 / 2.0f), target_distance);
                    // allow_attack_error_pitch = 0.02f;
                    if (shoot_judge->target_data.v_yaw < 5.0f)
                    {
                        allow_attack_error_pitch = 0.02f;
                    }
                    else
                    {
                        allow_attack_error_pitch = 0.2f;
                    }
                    if (shoot_judge->target_data.id == ARMOR_HERO)
                    {
                        allow_attack_error_yaw = atan2f((LARGE_ARM0R_WIDTH / 2.0f) + 0.03f, target_distance);
                    }
                    else
                    {
                        if (shoot_judge->target_data.id == ARMOR_OUTPOST)
                        {
                            allow_attack_error_yaw = atan2f((SMALL_ARMOR_WIDTH / 2.0f), target_distance);
                            // allow_attack_error_yaw = 0.1f;
                        }
                        else
                        {
                            if (shoot_judge->target_data.v_yaw < 5.0f)
                            {
                                allow_attack_error_yaw = atan2f((SMALL_ARMOR_WIDTH / 2.0f) + 0.03f, target_distance);
                            }
                            else
                            {
                                allow_attack_error_yaw = 0.2f;
                            }
                        }
                    }
                    fp32 yaw_error = shoot_judge->aim_armor_angle.gimbal_yaw - shoot_judge->vision_angle_point->Yaw;
                    fp32 pitch_error = shoot_judge->aim_armor_angle.gimbal_pitch - (shoot_judge->vision_angle_point->
                        Pitch);
                    // 小于一角度开始击打
                    if (fabs(yaw_error) <= fabs(allow_attack_error_yaw) && fabs(pitch_error) <= fabs(
                        allow_attack_error_pitch))
                    {
                        shoot_judge->shoot_vision_control.shoot_command = SHOOT_ATTACK;
                        if (shoot_judge->vision_receive_point->receive_packet.id == ARMOR_OUTPOST)
                        {
                            shoot_judge->shoot_vision_control.shoot_freq = 8.0f;
                        }
                        else
                        {
                            shoot_judge->shoot_vision_control.shoot_freq = 8.0f;
                        }
                    }
                    else
                    {
                        shoot_judge->shoot_vision_control.shoot_command = SHOOT_STOP_ATTACK;
                    }
                }
                else
                {
                    shoot_judge->shoot_vision_control.shoot_command = SHOOT_STOP_ATTACK;
                }
            }
            else
            {
                shoot_judge->shoot_vision_control.shoot_command = SHOOT_STOP_ATTACK;
            }
        }
        else
        {
            shoot_judge->shoot_vision_control.shoot_command = SHOOT_STOP_ATTACK;
        }
    }
    else
    {
        shoot_judge->shoot_vision_control.shoot_command = SHOOT_STOP_ATTACK;
    }
}

static void set_vision_send_packet(vision_control_t* set_send_packet)
{
    set_send_packet->send_packet.header = LOWER_TO_HIGH_HEAD;
    set_send_packet->send_packet.detect_color = set_send_packet->detect_armor_color;
    set_send_packet->send_packet.roll = set_send_packet->vision_angle_point->Roll;
    set_send_packet->send_packet.pitch = set_send_packet->vision_angle_point->Pitch;
    set_send_packet->send_packet.yaw = set_send_packet->vision_angle_point->Yaw;
    set_send_packet->send_packet.aim_x = set_send_packet->robot_gimbal_aim_vector.x;
    set_send_packet->send_packet.aim_y = set_send_packet->robot_gimbal_aim_vector.y;
    set_send_packet->send_packet.aim_z = set_send_packet->robot_gimbal_aim_vector.z;
}


void send_packet(vision_control_t* send)
{
    if (send == NULL)
    {
        return;
    }
    //添加CRC16到结尾
    append_CRC16_check_sum((uint8_t*)&send->send_packet, sizeof(send->send_packet));
    //发送数据
    CDC_Transmit_HS((uint8_t*)&send->send_packet, sizeof(send->send_packet));
}

void receive_decode(uint8_t* buf, uint32_t len)
{
    if (buf == NULL || len < 2)
    {
        return;
    }
    //CRC校验
    if (verify_CRC16_check_sum(buf, len))
    {
        receive_packet_t temp_packet = {0};
        // 拷贝接收到的数据到临时内存中
        memcpy(&temp_packet, buf, sizeof(receive_packet_t));
        if (temp_packet.header == HIGH_TO_LOWER_HEAD)
        {
            // 数据正确，将临时数据拷贝到接收数据包中
            memcpy(&vision_receive.receive_packet, &temp_packet, sizeof(receive_packet_t));
            // 接收数据数据状态标志为未读取
            vision_receive.receive_state = UNLOADED;

            // 保存时间
            vision_receive.last_receive_time = vision_receive.current_receive_time;
            // 记录当前接收数据的时间
            vision_receive.current_receive_time = TIME_MS_TO_S(HAL_GetTick());
            //计算时间间隔
            vision_receive.interval_time = vision_receive.current_receive_time - vision_receive.last_receive_time;
        }
    }
    error_count_time = 0;
    // vision_navigation_pcaket(&navigation_rxfifo, buf, len);
    // vision_receive_packet(&vision_ctr, buf, len);
    // if (vision_ctr.vision_chassis.game_progress != 4)
    // {
    //     vision_ctr.Rx_data.fire = 0;
    // }
    vision_receive_SP_packet(&vision_ctr_SP, buf, len);
}

/**
 * @brief 初始化弹道计算的参数
 *
 * @param solve_trajectory 弹道计算结构体
 * @param k1 弹道参数
 * @param init_flight_time 初始飞行时间估计值
 * @param time_bias 固有间隔时间
 * @param z_static yaw轴电机到枪口水平面的垂直距离
 * @param distance_static 枪口前推距离
 * @param pitch_static 枪口pitch轴偏差
 */
static void solve_trajectory_param_init(solve_trajectory_t* solve_trajectory, fp32 k1, fp32 init_flight_time,
                                        fp32 time_bias, fp32 z_static, fp32 distance_static, fp32 pitch_static)
{
    solve_trajectory->k1 = k1;
    solve_trajectory->flight_time = init_flight_time;
    solve_trajectory->time_bias = time_bias;
    solve_trajectory->z_static = z_static;
    solve_trajectory->distance_static = distance_static;
    solve_trajectory->current_bullet_speed = BEGIN_SET_BULLET_SPEED;
    solve_trajectory->pitch_static = pitch_static;
}


/**
 * @brief 计算子弹落点
 * @author yuanluochen
 *
 * @param solve_trajectory 弹道计算结构体
 * @param x 水平距离
 * @param bullet_speed 弹速
 * @param theta 仰角
 * @return 子弹落点
 */
static float calc_bullet_drop(solve_trajectory_t* solve_trajectory, float x, float bullet_speed, float theta)
{
    solve_trajectory->flight_time = (float)((exp(solve_trajectory->k1 * x) - 1) / (
        solve_trajectory->k1 * bullet_speed * cos(theta)));
    //计算子弹落点高度
    fp32 bullet_drop_z = (float)(bullet_speed * sin(theta) * solve_trajectory->flight_time - 0.5f * GRAVITY * pow(
        solve_trajectory->flight_time, 2));
    return bullet_drop_z;
}

/**
 * @brief 计算弹道落点 -- 完全空气阻力模型 该模型适用于大仰角击打的击打
 * @author yuanluochen
 *
 * @param solve_trajectory 弹道解算结构体
 * @param x 距离
 * @param bullet_speed 弹速
 * @param theta 仰角
 * @return 弹道落点
 */
static float calc_bullet_drop_in_complete_air(solve_trajectory_t* solve_trajectory, float x, float bullet_speed,
                                              float theta)
{
    //子弹落点高度
    fp32 bullet_drop_z = 0;
    //计算总飞行时间
    solve_trajectory->flight_time = (float)((exp(solve_trajectory->k1 * x) - 1) / (
        solve_trajectory->k1 * bullet_speed * cos(theta)));
    // printf("飞行时间%f", solve_trajectory->flight_time);
    if (theta > 0)
    {
        //补偿空气阻力系数 对竖直方向
        //上升过程中 子弹速度方向向量的角度逐渐趋近于0，竖直空气阻力 hat(f_z) = f_z * sin(theta) 会趋近于零 ，水平空气阻力 hat(f_x) = f_x * cos(theta) 会趋近于 f_x ，所以要对竖直空气阻力系数进行补偿
        fp32 k_z = solve_trajectory->k1 * (1 / sin(theta));
        // 上升段
        // 初始竖直飞行速度
        fp32 v_z_0 = bullet_speed * sin(theta);
        // 计算上升段最大飞行时间
        fp32 max_flight_up_time = (1 / sqrt(k_z * GRAVITY)) * atan(sqrt(k_z / GRAVITY) * v_z_0);
        // 判断总飞行时间是否小于上升最大飞行时间
        if (solve_trajectory->flight_time <= max_flight_up_time)
        {
            // 子弹存在上升段
            bullet_drop_z = (1 / k_z) * log(
                cos(sqrt(k_z * GRAVITY) * (max_flight_up_time - solve_trajectory->flight_time)) / cos(
                    sqrt(k_z * GRAVITY) * max_flight_up_time));
        }
        else
        {
            // 超过最大上升飞行时间 -- 存在下降段
            // 计算最大高度
            fp32 z_max = (1 / (2 * k_z)) * log(1 + (k_z / GRAVITY) * pow(v_z_0, 2));
            // 计算下降
            bullet_drop_z = z_max - 0.5f * GRAVITY * pow((solve_trajectory->flight_time - max_flight_up_time), 2);
        }
    }
    else
    {
        bullet_drop_z = (float)(bullet_speed * sin(theta) * solve_trajectory->flight_time - 0.5f * GRAVITY * pow(
            solve_trajectory->flight_time, 2));
    }
    return bullet_drop_z;
}

/**
 * @brief 四阶龙格库塔法拟合弹道 -- 暂时不能用（没有飞行时间），可以用来做对比用
 *
 * @param solve_trajectory 弹道解算结构体
 * @param x 距离
 * @param z 高度
 * @param bullet_speed 弹速
 * @param theta 仰角
 * @return 弹道落点
 */
static float calc_bullet_drop_in_RK4(solve_trajectory_t* solve_trajectory, float x, float z, float bullet_speed,
                                     float theta)
{
    //算一个飞行时间，用完全空气阻力模型拟的，给自瞄预测用的
    solve_trajectory->flight_time = (float)((exp(solve_trajectory->k1 * x) - 1) / (
        solve_trajectory->k1 * bullet_speed * cos(theta)));
    // 初始化
    fp32 cur_x = x;
    fp32 cur_z = z;
    fp32 p = tan(theta / 180 * PI);
    fp32 v = bullet_speed;
    fp32 u = v / sqrt(1 + pow(p, 2));
    fp32 delta_x = x / RK_ITER;
    for (int j = 0; j < RK_ITER; j++)
    {
        fp32 k1_u = -solve_trajectory->k1 * u * sqrt(1 + pow(p, 2));
        fp32 k1_p = -GRAVITY / pow(u, 2);
        fp32 k1_u_sum = u + k1_u * (delta_x / 2);
        fp32 k1_p_sum = p + k1_p * (delta_x / 2);

        fp32 k2_u = -solve_trajectory->k1 * k1_u_sum * sqrt(1 + pow(k1_p_sum, 2));
        fp32 k2_p = -GRAVITY / pow(k1_u_sum, 2);
        fp32 k2_u_sum = u + k2_u * (delta_x / 2);
        fp32 k2_p_sum = p + k2_p * (delta_x / 2);

        fp32 k3_u = -solve_trajectory->k1 * k2_u_sum * sqrt(1 + pow(k2_p_sum, 2));
        fp32 k3_p = -GRAVITY / pow(k2_u_sum, 2);
        fp32 k3_u_sum = u + k3_u * (delta_x / 2);
        fp32 k3_p_sum = p + k3_p * (delta_x / 2);

        fp32 k4_u = -solve_trajectory->k1 * k3_u_sum * sqrt(1 + pow(k3_p_sum, 2));
        fp32 k4_p = -GRAVITY / pow(k3_u_sum, 2);

        u += (delta_x / 6) * (k1_u + 2 * k2_u + 2 * k3_u + k4_u);
        p += (delta_x / 6) * (k1_p + 2 * k2_p + 2 * k3_p + k4_p);

        cur_x += delta_x;
        cur_z += p * delta_x;
    }
    return cur_z;
}

/**
 * @brief 二维平面弹道模型，计算pitch轴的仰角，
 * @author yuanluochen
 *
 * @param solve_tragectory 弹道计算结构体
 * @param x 水平距离
 * @param z 竖直距离
 * @param x_offset 以机器人转轴坐标系为父坐标系，以发射最大速度点为子坐标系的x轴偏移量
 * @param z_offset 以机器人转轴坐标系为父坐标系，以发射最大速度点为子坐标系的y轴偏移量
 * @param theta_offset 枪管装歪了，装配误差补偿
 * @param bullet_speed 弹速
 * @param mode 计算模式：
          置 0 单方向空气阻力模型
          置 1 完全空气阻力模型
          置 2 RK4
 * @return 返回pitch轴数值
 */
static float calc_target_position_pitch_angle(solve_trajectory_t* solve_trajectory, fp32 x, fp32 z, fp32 x_offset,
                                              fp32 z_offset, fp32 theta_offset, int mode)
{
    int count = 0;
    // 计算落点高度
    float bullet_drop_z = 0;
    //云台瞄准向量
    float aim_z = z;

    // 二维平面的打击角
    float theta = 0;
    // 计算值与真实值之间的误差
    float calc_and_actual_error = 0;
    // 比例迭代法
    for (int i = 0; i < MAX_ITERATE_COUNT; i++)
    {
        // 计算仰角
        theta = atan2(aim_z, x) + theta_offset;
        // 坐标系变换，从机器人转轴系变为发射最大速度位置坐标系
        // 计算子弹落点高度
        if (mode == 1)
        {
            bullet_drop_z = calc_bullet_drop_in_complete_air(solve_trajectory,
                                                             x - (arm_cos_f32(theta) * x_offset - arm_sin_f32(theta) *
                                                                 z_offset), solve_trajectory->current_bullet_speed,
                                                             theta) + (arm_sin_f32(theta) * x_offset + arm_cos_f32(
                theta) * z_offset);
        }
        else if (mode == 2)
        {
            bullet_drop_z = calc_bullet_drop_in_RK4(solve_trajectory,
                                                    x - (arm_cos_f32(theta) * x_offset - arm_sin_f32(theta) * z_offset),
                                                    aim_z - (arm_sin_f32(theta) * x_offset + arm_cos_f32(theta) *
                                                        z_offset), solve_trajectory->current_bullet_speed,
                                                    theta) + (arm_sin_f32(theta) * x_offset + arm_cos_f32(theta) *
                z_offset);
        }
        else
        {
            bullet_drop_z = calc_bullet_drop(solve_trajectory,
                                             x - (arm_cos_f32(theta) * x_offset - arm_sin_f32(theta) * z_offset),
                                             solve_trajectory->current_bullet_speed, theta) +
                (arm_sin_f32(theta) * x_offset + arm_cos_f32(theta) * z_offset);
        }

        // 计算误差
        calc_and_actual_error = z - bullet_drop_z;
        // 对瞄准高度进行补偿
        aim_z += calc_and_actual_error * ITERATE_SCALE_FACTOR;
        // printf("第%d次瞄准，发射系x:%f, z补偿%f, z发射系落点%f ,z机体系落点%f\n", count, x - (arm_cos_f32(theta) * x_offset), (arm_sin_f32(theta) * x_offset + arm_cos_f32(theta) * z_offset), bullet_drop_z - (arm_sin_f32(theta) * x_offset + arm_cos_f32(theta) * z_offset), bullet_drop_z);
        // 判断误差是否符合精度要求
        count++;
        if (fabs(calc_and_actual_error) < PRECISION)
        {
            break;
        }
    }
    // printf("x = %f, 原始pitch = %f, pitch = %f, 迭代次数 = %d\n", x, -atan2(z, x) * 180 / 3.14 , -(theta * 180 / 3.14), count);
    //由于为右手系，theta为向下为正，所以置负
    return -theta;
}

static vision_receive_t* get_vision_receive_point(void)
{
    return &vision_receive;
}

//获取当前视觉是否识别到目标
bool_t judge_vision_appear_target(void)
{
    return vision_control.vision_target_appear_state == TARGET_APPEAR;
}

uint8_t judge_appear_target_back(void)
{
    return vision_ctr_SP.Rx_data.go_behind;
}

bool_t judge_appear_target_any(void)
{
    // return (vision_ctr.Rx_data.distance != -1.0f);
    return (vision_ctr_SP.Rx_data.mode != 0);
}

bool_t judge_appear_fire(void)
{
    // return (vision_ctr.Rx_data.fire != 0);
    return (vision_ctr_SP.Rx_data.mode == 2);
}

// 获取上位机云台命令
const gimbal_vision_control_t* get_vision_gimbal_point(void)
{
    return &vision_control.gimbal_vision_control;
}


// 获取上位机发射命令
const shoot_vision_control_t* get_vision_shoot_point(void)
{
    return &vision_control.shoot_vision_control;
}
