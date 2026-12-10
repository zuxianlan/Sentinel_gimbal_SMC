
/**
 * @brief 云台陀螺仪对应关系
 * x pitch
 * z yaw
 */

#ifndef CRT_BOOSTER_MOTOR_H
#define CRT_BOOSTER_MOTOR_H

/* Includes ------------------------------------------------------------------*/

#include "motor_dji.h"
#include "filter.h"



typedef struct {
    Class_Filter_Fourier Filter_Fourier_Omega;
    Motor_C620 motor;
} Shoot_Motor_DJI_C620;

/* Exported function declarations --------------------------------------------*/


/**
 * @brief 定时器回调函数
 *
 * @param motor 指向摩擦轮电机结构体的指针
 */
void Shoot_Motor_DJI_C620_TIM_Calculate_PeriodElapsedCallback(Shoot_Motor_DJI_C620* motor);

#endif