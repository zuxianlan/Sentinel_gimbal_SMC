#ifndef _SMC_PITCH_H_
#define _SMC_PITCH_H_

#include "stm32h7xx_hal.h"
#include "math.h"

/* ========== 采样周期 ========== */
#define SMC_TS          0.001f      // 1kHz
#define SMC_I_MAX       10.0f       // 积分限幅

/* ========== SMC Pitch 结构体 ========== */
typedef struct {
    float J;
    float K;
    float c1;
    float c2;
    float epsilon;
    float limit;
    float u_max;
    float error_eps;

    float ref;

    float angle;
    float ang_vel;

    float u;

    float error;
    float error_integral;
    float dref;
    float refl;
    float s;
    float e_dot;
} SMC_Pitch_t;

extern SMC_Pitch_t PitchSMC;

void SMC_Pitch_Init(SMC_Pitch_t *smc,
                    float J, float K, float c1, float c2,
                    float epsilon, float limit, float u_max,
                    float error_eps);

void SMC_Pitch_Tick(SMC_Pitch_t *smc, float angle_now, float angle_vel);

void SMC_Pitch_Clear(SMC_Pitch_t *smc);

#endif