

/**
 * @brief 云台陀螺仪对应关系
 * x pitch
 * z yaw
 */

/* Includes ------------------------------------------------------------------*/

#include "shoot_motor.h"

#include "shoot_task.h"

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/


/* Private function declarations ---------------------------------------------*/


/* Function implementations -------------------------------------------------*/
void Shoot_PID_Calculate(Shoot_Motor_DJI_C620* motor);

/**
 * @brief TIM定时器中断计算回调函数, 计算周期取决于电机反馈周期
 *
 */
void Shoot_Motor_DJI_C620_TIM_Calculate_PeriodElapsedCallback(Shoot_Motor_DJI_C620* motor)
{
    Filter_Fourier_Set_Now(&motor->Filter_Fourier_Omega, motor->motor.Rx_Data.Now_Omega);
    Filter_Fourier_TIM_Calculate_PeriodElapsedCallback(&motor->Filter_Fourier_Omega);

    Shoot_PID_Calculate(motor);
    if (motor->motor.Target_Current<5.0f && motor->motor.Target_Current>-5.0f) {
        motor->motor.Target_Current = 0.0f;
    }
    float tmp_value = motor->motor.Target_Current + motor->motor.Feedforward_Current;
    Math_Constrain(&tmp_value, -motor->motor.Current_Max, motor->motor.Current_Max);
    motor->motor.Out = tmp_value * C620_Current_To_Out;
    if (abs(motor->Filter_Fourier_Omega.Out) < 400)
    {
        motor->motor.Out = tmp_value * C620_Current_To_Out;
    }
    else
    {
        if (tmp_value * C620_Current_To_Out > 4800)
        {
            motor->motor.Out = 4800;
        }
        if (tmp_value * C620_Current_To_Out < -4800)
        {
            motor->motor.Out = -4800;
        }
    }
    Motor_C620_Output(&motor->motor);
}

/**
 * @brief 计算PID
 *
 */
void Shoot_PID_Calculate(Shoot_Motor_DJI_C620* motor)
{
    switch (motor->motor.Control_Method)
    {
    case (Motor_DJI_Control_Method_CURRENT):
    {
        break;
    }
    case (Motor_DJI_Control_Method_OMEGA):
    {
        motor->motor.PID_Omega.Target = motor->motor.Target_Omega + motor->motor.Feedforward_Omega;
        motor->motor.PID_Omega.Now = motor->Filter_Fourier_Omega.Out;
        PID_TIM_Adjust_PeriodElapsedCallback(&motor->motor.PID_Omega);

        motor->motor.Target_Current = motor->motor.PID_Omega.Out;

        break;
    }
    case (Motor_DJI_Control_Method_ANGLE):
    {
        // PID_Angle.Set_Target(motor->Target_Angle);
        // PID_Angle.Set_Now(Rx_Data.Now_Angle);
        // PID_Angle.TIM_Calculate_PeriodElapsedCallback();
        //
        // motor->Target_Omega = PID_Angle.Get_Out();
        //
        // PID_Omega.Set_Target(motor->Target_Omega + motor->Feedforward_Omega);
        // PID_Omega.Set_Now(motor->Filter_Fourier_Omega.Get_Out());
        // PID_Omega.TIM_Calculate_PeriodElapsedCallback();
        //
        // motor->Target_Current = PID_Omega.Get_Out();

        break;
    }
    default:
    {
        motor->motor.Target_Current = 0.0f;
        break;
    }
    }
    motor->motor.Feedforward_Current = 0.0f;
    motor->motor.Feedforward_Omega = 0.0f;
}

