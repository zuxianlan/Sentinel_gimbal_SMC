#include "smc.h"
#include "gimbal_task.h"

SMC_Pitch_t PitchSMC;

/* ========== 饱和函数（limit 必须为 1.0） ========== */
static float Sat(float s, float epsilon, float limit)
{
    float y = s / epsilon;
    if (fabsf(y) <= limit)
        return y;
    else
        return (y > 0.0f) ? 1.0f : -1.0f;
}

/* ========== 初始化 ========== */
void SMC_Pitch_Init(SMC_Pitch_t *smc,
                    float J, float K, float c1, float c2,
                    float epsilon, float limit, float u_max,
                    float error_eps)
{
    smc->J         = J;
    smc->K         = K;
    smc->c1        = c1;
    smc->c2        = c2;
    smc->epsilon   = epsilon;
    smc->limit     = limit;
    smc->u_max     = u_max;
    smc->error_eps = error_eps;

    smc->ref = 0.0f;
    smc->angle = 0.0f;
    smc->ang_vel = 0.0f;
    smc->u = 0.0f;
    smc->error = 0.0f;
    smc->error_integral = 0.0f;
    smc->dref = 0.0f;
    smc->refl = 0.0f;
    smc->s = 0.0f;
    smc->e_dot = 0.0f;
}

/* ========== 清除积分（死亡/失能时必调） ========== */
void SMC_Pitch_Clear(SMC_Pitch_t *smc)
{
    smc->error = 0.0f;
    smc->error_integral = 0.0f;
    smc->dref = 0.0f;
    smc->refl = 0.0f;
    smc->s = 0.0f;
    smc->u = 0.0f;
    smc->e_dot = 0.0f;
}

/* ========== 更新 ========== */
void SMC_Pitch_Tick(SMC_Pitch_t *smc, float angle_now, float angle_vel)
{
    /* 1. 读反馈 */
    smc->angle   = angle_now;
    smc->ang_vel = angle_vel;

    /* 2. 位置误差 */
    smc->error = smc->angle - smc->ref;

    /* 3. 目标值一阶导 */
    smc->dref = (smc->ref - smc->refl) / SMC_TS;

    /* 4. ★ 提前返回前先更新 refl，避免下拍 dref 出现尖峰 */
    smc->refl = smc->ref;

    /* 5. 误差下限 */
    if (fabsf(smc->error) < 0.035f) {          /* 只有大误差时才不积分 */
        smc->error_integral += smc->error * SMC_TS;
        if (smc->error_integral >  SMC_I_MAX) smc->error_integral =  SMC_I_MAX;
        if (smc->error_integral < -SMC_I_MAX) smc->error_integral = -SMC_I_MAX;
    }

    /* 6. 位置误差积分 */
    smc->error_integral += smc->error * SMC_TS;

    /* 7. 积分限幅 */
    if (smc->error_integral >  SMC_I_MAX) smc->error_integral =  SMC_I_MAX;
    if (smc->error_integral < -SMC_I_MAX) smc->error_integral = -SMC_I_MAX;

    /* 8. 角速度误差 */
    //smc->e_dot = smc->ang_vel - smc->dref;// - gimbal_control.gimbal_pitch_j4310.dm_gimbal_motor.Feedforward_Omega;;
    smc->e_dot = smc->ang_vel - gimbal_control.gimbal_pitch_j4310.dm_gimbal_motor.Feedforward_Omega;;

    /* 9. 滑模面 */
    smc->s = smc->c1 * smc->error
           + smc->e_dot
           + smc->c2 * smc->error_integral;

    /* 10. 饱和函数 */
    float fun = Sat(smc->s, smc->epsilon, smc->limit);

    /* 11. 控制律 */
    smc->u = smc->J * ( -smc->c1    * smc->e_dot
                        -smc->c2    * smc->error
                        -smc->K     * smc->s
                        -smc->epsilon * fun );

    /* 12. 输出限幅 */
    if (smc->u >  smc->u_max) smc->u =  smc->u_max;
    if (smc->u < -smc->u_max) smc->u = -smc->u_max;
}