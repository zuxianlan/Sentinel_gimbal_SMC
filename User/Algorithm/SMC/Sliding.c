/**
 * @file    Sliding.c
 * @brief   滑模控制器（SMC）C 语言实现
 *
 * 本文件由原 Sliding.cpp 移植而来，原文件保持不变。
 * 编码：UTF-8（中文注释）。
 *
 * 设计说明：
 *  - 原 C++ 的 class cSMC 在 C 中变成“struct cSMC + 一组函数”；
 *    所有接口函数第一个参数都是 cSMC *self。
 *  - 原 private 的 OutContinuation / Signal / Sat 在 C 中改为 static，
 *    只在本文件内部可见。
 *  - 原函数重载改为不同函数名，具体对应关系见 Sliding.h 顶部注释。
 */

#include "Sliding.h"

#include <math.h>
#include <string.h>

/* ============================ 内部工具 ============================ */

/* 超螺旋积分增益调度：远处积分快，近处积分慢。
 * 调度量用位置误差 |e|，阈值单位 rad。
 * 可通过编译选项覆盖这三个宏。 */
#ifndef SMC_ST_K2_NEAR_E
#define SMC_ST_K2_NEAR_E 0.01f
#endif
#ifndef SMC_ST_K2_FAR_E
#define SMC_ST_K2_FAR_E 0.02f
#endif
#ifndef SMC_ST_K2_NEAR_SCALE
#define SMC_ST_K2_NEAR_SCALE 0.4f
#endif

/**
 * @brief 符号函数。
 * @param s 输入值
 * @return s>0 返回 1.0f；s<0 返回 -1.0f；s==0 返回 0.0f
 */
static float cSMC_Signal(float s)
{
    if (s > 0.0f) {
        return 1.0f;
    }
    if (s < 0.0f) {
        return -1.0f;
    }
    return 0.0f;
}

/**
 * @brief 饱和函数，用来代替 sign(s) 以减小抖振。
 *
 * 计算 y = s / epsilon：
 *  - |y| <= limit：返回 y（线性区）；
 *  - 否则返回 sign(y)（饱和区，输出 ±1）。
 *
 * 注意：控制器里乘的是 epsilon * Sat(s)：
 *  - 线性区：epsilon * (s/epsilon) = s；
 *  - 饱和区：epsilon * (±1) = ±epsilon。
 * 所以 epsilon 同时影响边界层宽度和切换增益。
 *
 * @param self 控制器对象（读取 epsilon / limit）
 * @param s    滑模变量
 * @return 饱和后的值
 */
static float cSMC_Sat(cSMC *self, float s)
{
    float y;

    /* 防止 epsilon 未配置时除零：退化为普通符号函数 */
    if (self->smc.param.epsilon == 0.0f) {
        return cSMC_Signal(s);
    }

    y = s / self->smc.param.epsilon;

    if (fabsf(y) <= self->smc.limit) {
        return y;
    }

    return cSMC_Signal(y);
}

/**
 * @brief sigmoid 切换函数（抖振抑制）。
 *
 * 公式：
 *     G(s) = (1 - exp(-a*s)) / (1 + exp(-a*s)) = tanh(a*s/2),  a>0
 *
 * 特点：
 *  - s 远离 0 时 G(s) 趋近 ±1；
 *  - s 靠近 0 时 G(s) 连续、光滑，避免 sign 的硬切换；
 *  - a 越大越接近 sign（抖振大、误差小）；
 *  - a 越小越平滑（抖振小、误差大）。
 *
 * @param self 控制器对象（读取 sigmoid_a）
 * @param s    滑模变量
 * @return G(s)，范围 (-1, 1)
 */
static float cSMC_Sigmoid(cSMC *self, float s)
{
    float a = self->smc.param.sigmoid_a;

    /* a 未配置时退回饱和函数，避免输出恒为 0 */
    if (a <= 0.0f) {
        return cSMC_Sat(self, s);
    }

    /* (1 - exp(-a*s)) / (1 + exp(-a*s)) 与 tanh(a*s/2) 等价 */
    return tanhf(0.5f * a * s);
}

/**
 * @brief 按 switch_func 选择切换函数。
 *
 * 这是抖振抑制的统一入口：
 *  - SWITCH_SAT     -> 饱和函数；
 *  - SWITCH_SIGMOID -> sigmoid 函数；
 *  - SWITCH_SIGN    -> 纯符号函数（调试/对比用）。
 *
 * @param self 控制器对象
 * @param s    滑模变量
 * @return 切换函数输出
 */
static float cSMC_Switching(cSMC *self, float s)
{
    switch (self->smc.switch_func) {
    case SWITCH_SIGMOID:
        return cSMC_Sigmoid(self, s);
    case SWITCH_SIGN:
        return cSMC_Signal(s);
    case SWITCH_SAT:
    default:
        return cSMC_Sat(self, s);
    }
}

/**
 * @brief 参数切换时对积分项做比例缩放，保证控制输出连续。
 *
 * 原 C++ 逻辑：按 K、c2、c 的比例缩放积分，避免切换参数瞬间输出跳变。
 * C 版本保留同样思路，并对除零做了保护。
 *
 * @param self 控制器对象（param 已是新参数，param_last 是旧参数）
 */
static void cSMC_OutContinuation(cSMC *self)
{
    float k_ratio = 1.0f;
    float c2_ratio = 1.0f;
    float c_ratio = 1.0f;

    if (self->smc.param.K != 0.0f && self->smc.param.c2 != 0.0f) {
        k_ratio = self->smc.param_last.K / self->smc.param.K;
        c2_ratio = self->smc.param_last.c2 / self->smc.param.c2;

        /* 原逻辑没有保护 c==0；这里分母为 0 时比例取 1，避免除零 */
        if (self->smc.param.c != 0.0f) {
            c_ratio = self->smc.param_last.c / self->smc.param.c;
        }

        self->smc.error.p_error_integral *= k_ratio * c2_ratio;
        self->smc.error.v_error_integral *= k_ratio * c_ratio;
    }

    self->smc.param_last = self->smc.param;
}

/* ============================ 公共接口 ============================ */

/**
 * @brief 初始化控制器。
 *
 * 原 C++ 的 Init() 只清了部分字段，p_error_integral、tar_differential_last 等
 * 没有初始化；C 版本先 memset 整个对象，再设置默认模式，避免未初始化值。
 *
 * @param self 控制器对象
 * @param func 切换函数：SWITCH_SAT / SWITCH_SIGMOID / SWITCH_SIGN
 * @param a    sigmoid 斜率 a>0；SWITCH_SIGMOID 时使用，其他切换函数忽略
 */
void cSMC_Init(cSMC *self, SwitchFunc func, float a)
{
    if (self == NULL) {
        return;
    }

    memset(self, 0, sizeof(*self));

    /* 默认使用线性滑模面 + 指数趋近律；后续 SetParam 会覆盖 flag */
    self->smc.flag = EXPONENT;

    /* 初始化时选择切换函数 */
    switch (func) {
    case SWITCH_SIGMOID:
        if (a > 0.0f) {
            self->smc.switch_func = SWITCH_SIGMOID;
            self->smc.param.sigmoid_a = a;
        } else {
            /* a<=0 时 sigmoid 没有意义，退回饱和函数 */
            self->smc.switch_func = SWITCH_SAT;
        }
        break;

    case SWITCH_SIGN:
        self->smc.switch_func = SWITCH_SIGN;
        break;

    case SWITCH_SAT:
    default:
        self->smc.switch_func = SWITCH_SAT;
        break;
    }

    /* 超螺旋积分状态清零 */
    self->smc.st_integral = 0.0f;

    /* 其余参数（J/K/c/epsilon/u_max/limit 等）由 SetParam 设置 */
}

/**
 * @brief 设置 EXPONENT / POWER / VELSMC 参数。
 * @param self    控制器对象
 * @param J       等效转动惯量
 * @param K       趋近律增益
 * @param c       线性滑模面系数（VELSMC 时为积分系数）
 * @param epsilon 切换增益（POWER 模式下为幂次指数）
 * @param limit   饱和函数线性区边界
 * @param u_max   输出限幅
 * @param flag    EXPONENT / POWER / VELSMC
 * @param pos_esp 位置误差死区
 */
void cSMC_SetParam(cSMC *self, float J, float K, float c, float epsilon,
                   float limit, float u_max, Rmode flag, float pos_esp)
{
    if (self == NULL) {
        return;
    }

    /* 终端/超螺旋/NFTSMC 参数结构不同，必须用各自的 setter */
    if (flag == TSMC || flag == FTSMC || flag == SUPERTWISTING || flag == NFTSMC) {
        return;
    }

    self->smc.param.J = J;
    self->smc.param.K = K;
    self->smc.param.c = c;
    self->smc.error.pos_error_eps = pos_esp;
    self->smc.flag = flag;
    self->smc.param.epsilon = epsilon;
    self->smc.u_max = u_max;
    self->smc.limit = limit;

    /* 参数切换时做输出连续化，并记录 param_last */
    cSMC_OutContinuation(self);
}

/**
 * @brief 设置 TSMC（终端滑模）参数。
 * @param self    控制器对象
 * @param J       等效转动惯量
 * @param K       趋近律增益
 * @param p       正奇数，p>q
 * @param q       正奇数
 * @param beta    终端项系数，>0
 * @param epsilon 切换增益
 * @param limit   饱和函数线性区边界
 * @param u_max   输出限幅
 * @param flag    建议传 TSMC
 * @param pos_esp 位置误差死区
 */
void cSMC_SetParamTSMC(cSMC *self, float J, float K, float p, float q,
                        float beta, float epsilon, float limit, float u_max,
                        Rmode flag, float pos_esp)
{
    if (self == NULL) {
        return;
    }

    self->smc.param.J = J;
    self->smc.param.K = K;
    self->smc.param.p = p;
    self->smc.param.q = q;
    self->smc.param.beta = beta;
    self->smc.error.pos_error_eps = pos_esp;
    self->smc.flag = flag;
    self->smc.param.epsilon = epsilon;
    self->smc.u_max = u_max;
    self->smc.limit = limit;

    cSMC_OutContinuation(self);
}

/**
 * @brief 设置 FTSMC（快速终端滑模）参数。
 *
 * 滑模面：s = ė + αe + β|e|^γ sign(e)，0<γ<1
 * 控制律：u = J*(θ̈d - αė - βγ|e|^(γ-1)ė - K*s - ε*sat(s))
 *
 * 注意：FTSMC 在 e=0 处有 |e|^(γ-1) 奇异；实机建议用 NFTSMC。
 *
 * @param self    控制器对象
 * @param J       等效转动惯量
 * @param alpha   α>0
 * @param beta    β>0
 * @param gamma   γ，0<γ<1
 * @param K       趋近律增益
 * @param epsilon 切换增益
 * @param limit   饱和函数线性区边界（建议 1）
 * @param u_max   输出限幅
 * @param pos_esp 位置误差死区
 */
void cSMC_SetParamFTSMC(cSMC *self, float J, float alpha, float beta, float gamma,
                        float K, float epsilon, float limit, float u_max, float pos_esp)
{
    if (self == NULL) {
        return;
    }

    self->smc.param.J = J;
    self->smc.param.alpha = alpha;
    self->smc.param.beta = beta;
    self->smc.param.gamma1 = gamma;
    self->smc.param.K = K;
    self->smc.error.pos_error_eps = pos_esp;
    self->smc.flag = FTSMC;
    self->smc.param.epsilon = epsilon;
    self->smc.u_max = u_max;
    self->smc.limit = limit;

    cSMC_OutContinuation(self);
}

/**
 * @brief 设置 EISMC 参数。
 * @param self    控制器对象
 * @param J       等效转动惯量
 * @param K       趋近律增益
 * @param c1      滑模面比例系数
 * @param c2      滑模面积分系数
 * @param epsilon 切换增益
 * @param limit   饱和函数线性区边界
 * @param u_max   输出限幅
 * @param flag    建议传 EISMC
 * @param pos_esp 位置误差死区
 */
void cSMC_SetParamEISMC(cSMC *self, float J, float K, float c1, float c2,
                        float epsilon, float limit, float u_max,
                        Rmode flag, float pos_esp)
{
    if (self == NULL) {
        return;
    }

    self->smc.param.J = J;
    self->smc.param.K = K;
    self->smc.param.c1 = c1;
    self->smc.param.c2 = c2;
    self->smc.error.pos_error_eps = pos_esp;
    self->smc.flag = flag;
    self->smc.param.epsilon = epsilon;
    self->smc.u_max = u_max;
    self->smc.limit = limit;

    cSMC_OutContinuation(self);
}

/**
 * @brief 设置超螺旋滑模（SUPERTWISTING）参数。
 *
 * 滑模面：s = c*e + ė
 *
 * 控制律（带线性项的超螺旋）：
 *     u = J * ( -c*ė - K*s - k1*|s|^(1/2)*G(s) + v )
 *     v̇ = -k2*G(s)
 *
 * 其中 v 是积分状态 st_integral，G(s) 是 cSMC_Init/cSMC_SetSwitchFunc 选的切换函数。
 * K=0 且 G=sign 时退化为标准超螺旋；k1=k2=0 时等价于 EXPONENT（ε=0）。
 *
 * @param self    控制器对象
 * @param J       等效转动惯量
 * @param c       滑模面系数
 * @param K       线性趋近项增益（>=0）
 * @param k1      超螺旋第一增益（>=0）
 * @param k2      超螺旋第二增益（>=0）
 * @param u_max   输出限幅
 * @param pos_esp 位置误差死区
 */
void cSMC_SetParamSuperTwisting(cSMC *self, float J, float c, float K,
                                float k1, float k2, float u_max,
                                float pos_esp)
{
    if (self == NULL) {
        return;
    }

    self->smc.param.J = J;
    self->smc.param.c = c;
    self->smc.param.K = K;
    self->smc.param.k1 = k1;
    self->smc.param.k2 = k2;
    self->smc.error.pos_error_eps = pos_esp;
    self->smc.flag = SUPERTWISTING;
    self->smc.u_max = u_max;

    /* 切换模式时清掉旧积分，避免超螺旋积分从旧值开始 */
    self->smc.st_integral = 0.0f;

    /* 超螺旋不使用 p/v 误差积分，也不走 OutContinuation 的比例缩放；
       直接同步 param_last，保证之后切回其他模式时基准一致。 */
    self->smc.param_last = self->smc.param;
}

/**
 * @brief 设置速度环超螺旋滑模（VEL_SUPERTWISTING）参数。
 *
 * @param self    控制器对象
 * @param J       等效转动惯量（含 1/Kt 折算）
 * @param K       线性趋近项增益（>=0）
 * @param k1      超螺旋第一增益（>=0）
 * @param k2      超螺旋第二增益（>=0）
 * @param u_max   输出限幅
 * @param vol_eps 速度误差死区
 */
void cSMC_SetParamVelSuperTwisting(cSMC *self, float J, float K,
                                   float k1, float k2, float u_max,
                                   float vol_eps)
{
    if (self == NULL) {
        return;
    }

    self->smc.param.J = J;
    self->smc.param.c = 0.0f;
    self->smc.param.K = K;
    self->smc.param.k1 = k1;
    self->smc.param.k2 = k2;
    self->smc.error.vol_error_eps = vol_eps;
    self->smc.flag = VEL_SUPERTWISTING;
    self->smc.u_max = u_max;

    self->smc.st_integral = 0.0f;
    self->smc.param_last = self->smc.param;
}

/**
 * @brief 设置非奇异快速终端滑模（NFTSMC）参数。
 *
 * 滑模面：
 *     s = e + α*|e|^γ1*sign(e) + β*|ė|^γ2*sign(ė)
 *
 * 控制律：
 *     u = J * ( θ̈d
 *               - (1/(β*γ2)) * |ė|^(2-γ2)*sign(ė)
 *                 * (1 + α*γ1*|e|^(γ1-1))
 *               - K1*sat(s) - K2*s )
 *
 * 非奇异条件：1 < γ2 < 2，γ1 > 1，α>0，β>0，K1>0，K2>0。
 *
 * 注意：u = J*(...)，K1/K2 是括号内的加速度增益；
 *       J 很小时（例如 0.008），K1/K2 要按 1/J 放大，才能产生足够的力矩。
 *
 * @param self    控制器对象
 * @param J       等效转动惯量
 * @param alpha   α，>0
 * @param gamma1  γ1，>1
 * @param beta    β，>0
 * @param gamma2  γ2，1<γ2<2
 * @param K1      sign(s) 项增益，>0
 * @param K2      s 项增益，>0
 * @param epsilon 饱和函数切换参数
 * @param limit   饱和函数归一化阈值（建议 1）
 * @param u_max   输出限幅
 * @param pos_esp 位置误差死区
 */
void cSMC_SetParamNFTSMC(cSMC *self, float J,
                         float alpha, float gamma1, float beta, float gamma2,
                         float K1, float K2,
                         float epsilon, float limit, float u_max, float pos_esp)
{
    if (self == NULL) {
        return;
    }

    self->smc.param.J = J;
    self->smc.param.alpha = alpha;
    self->smc.param.gamma1 = gamma1;
    self->smc.param.beta = beta;
    self->smc.param.gamma2 = gamma2;
    self->smc.param.K1 = K1;
    self->smc.param.K2 = K2;
    self->smc.error.pos_error_eps = pos_esp;
    self->smc.flag = NFTSMC;
    self->smc.param.epsilon = epsilon;
    self->smc.u_max = u_max;
    self->smc.limit = limit;

    cSMC_OutContinuation(self);
}

/**
 * @brief 选择切换函数（饱和 / sigmoid / 纯符号）。
 *
 * @param self 控制器对象
 * @param func SWITCH_SAT、SWITCH_SIGMOID 或 SWITCH_SIGN
 * @param a    sigmoid 斜率 a>0；仅 SWITCH_SIGMOID 使用
 *
 * 例：
 *     cSMC_SetSwitchFunc(&smc, SWITCH_SIGMOID, 8.0f);
 */
void cSMC_SetSwitchFunc(cSMC *self, SwitchFunc func, float a)
{
    if (self == NULL) {
        return;
    }

    self->smc.switch_func = func;

    if (a > 0.0f) {
        self->smc.param.sigmoid_a = a;
    }
    /* 若 a<=0，保留原 sigmoid_a；若仍为 0，cSMC_Sigmoid 会退回 Sat */
}

/**
 * @brief 位置环误差更新（每个控制周期调用一次）。
 *
 * 目标值一阶导、二阶导都用后向差分近似：
 *   tar_differential        = (tar_now - tar_last) / SAMPLE_PERIOD
 *   tar_differential_second = (tar_differential - tar_differential_last) / SAMPLE_PERIOD
 *
 * 注意：SAMPLE_PERIOD 必须和实际调用周期一致，否则差分和积分都会失真。
 *
 * @param self    控制器对象
 * @param target  目标位置
 * @param pos_now 当前实际位置
 * @param vol_now 当前实际速度
 */
void cSMC_ErrorUpdatePosition(cSMC *self, float target, float pos_now, float vol_now)
{
    if (self == NULL) {
        return;
    }

    self->smc.error.tar_now = target;

    /* 目标值一阶导（差分） */
    self->smc.error.tar_differential =
        (self->smc.error.tar_now - self->smc.error.tar_last) / SAMPLE_PERIOD;

    /* 目标值二阶导（差分） */
    self->smc.error.tar_differential_second =
        (self->smc.error.tar_differential - self->smc.error.tar_differential_last)
        / SAMPLE_PERIOD;

    /* 位置误差、速度误差 */
    self->smc.error.p_error = pos_now - target;
    self->smc.error.v_error = vol_now - self->smc.error.tar_differential;

    /* 记录上一拍目标值 */
    self->smc.error.tar_last = self->smc.error.tar_now;

    /* 位置误差积分（原 C++ 版本未限幅；需要时可用 P_EORROR_INTEGRAL_MAX 做 anti-windup） */
    self->smc.error.p_error_integral += self->smc.error.p_error * SAMPLE_PERIOD;

    /* 记录上一拍目标一阶导 */
    self->smc.error.tar_differential_last = self->smc.error.tar_differential;

    /* 原 C++ 版本未赋值，C 版本补上，便于调试观察 */
    self->smc.error.pos_get = pos_now;
    self->smc.error.vol_get = vol_now;
}

/**
 * @brief 位置环误差更新（带目标速度前馈）。
 *
 * 和 cSMC_ErrorUpdatePosition() 的区别：
 *  - tar_differential 直接取 target_vol，不再做差分；
 *  - tar_differential_second 置 0；加速度前馈作为力矩直接加在输出上，不经过这里；
 *  - p_error = pos_now - target，v_error = vol_now - target_vol。
 *
 * 这样可以把 LQR 里的 (omega_ff - Gyro) 前馈直接传进来，
 * 不会出现“把速度误差当实际速度”而二次减目标速度的问题。
 *
 * @param self       控制器对象
 * @param target     目标位置
 * @param pos_now    当前实际位置
 * @param vol_now    当前实际速度
 * @param target_vol 目标速度（前馈）
 */
void cSMC_ErrorUpdatePositionWithFeedforward(cSMC *self, float target, float pos_now,
                                             float vol_now, float target_vol)
{
    if (self == NULL) {
        return;
    }

    self->smc.error.tar_now = target;
    self->smc.error.tar_differential = target_vol;
    self->smc.error.tar_differential_second = 0.0f;

    self->smc.error.p_error = pos_now - target;
    self->smc.error.v_error = vol_now - target_vol;

    self->smc.error.tar_last = target;
    self->smc.error.p_error_integral += self->smc.error.p_error * SAMPLE_PERIOD;
    self->smc.error.tar_differential_last = target_vol;

    self->smc.error.pos_get = pos_now;
    self->smc.error.vol_get = vol_now;
}

/**
 * @brief 速度环误差更新（每个控制周期调用一次）。
 *
 * 速度环只需要一阶误差：
 *   e  = ω - ω_d
 *   ė  = ω̇ - ω̇_d（控制器里不直接用，用 tar_differential 做前馈）
 *
 * @param self    控制器对象
 * @param target  目标速度
 * @param vol_now 当前实际速度
 */
void cSMC_ErrorUpdateVelocity(cSMC *self, float target, float vol_now)
{
    if (self == NULL) {
        return;
    }

    self->smc.error.tar_now = target;

    /* 目标速度的一阶导（差分） */
    self->smc.error.tar_differential =
        (self->smc.error.tar_now - self->smc.error.tar_last) / SAMPLE_PERIOD;

    /* 速度误差 = 实际速度 - 目标速度 */
    self->smc.error.v_error = vol_now - self->smc.error.tar_now;

    /* 速度误差积分（原 C++ 版本未限幅；需要时可用 V_EORROR_INTEGRAL_MAX 做 anti-windup） */
    self->smc.error.v_error_integral += self->smc.error.v_error * SAMPLE_PERIOD;

    self->smc.error.tar_last = self->smc.error.tar_now;

    /* 原 C++ 版本未赋值，C 版本补上，便于调试观察 */
    self->smc.error.vol_get = vol_now;
}

/**
 * @brief 清空运行状态（保留 param 参数）。
 *
 * 注意：原 C++ 的 Clear() 把 pos_error_eps 也清 0，
 * 之后如果不再调用 SetParam，位置死区会失效；这里保留原行为。
 *
 * 另外，原 C++ 没有清 u/s/error_last；C 版本补上，避免 Clear 后 Out() 读到旧值。
 *
 * @param self 控制器对象
 */
void cSMC_Clear(cSMC *self)
{
    if (self == NULL) {
        return;
    }

    self->smc.error.tar_now = 0.0f;
    self->smc.error.tar_last = 0.0f;
    self->smc.error.tar_differential = 0.0f;

    self->smc.error.p_error = 0.0f;
    self->smc.error.v_error = 0.0f;
    self->smc.error.v_error_integral = 0.0f;

    self->smc.error.pos_error_eps = 0.0f;
    self->smc.error.vol_error_eps = 0.0f;
    self->smc.error.pos_get = 0.0f;
    self->smc.error.vol_get = 0.0f;

    self->smc.error.tar_differential_second = 0.0f;
    self->smc.error.tar_differential_last = 0.0f;
    self->smc.error.p_error_integral = 0.0f;

    /* 以下四项原 C++ 版本未清，C 版本补上 */
    self->smc.error.error_last = 0.0f;
    self->smc.u = 0.0f;
    self->smc.s = 0.0f;
    self->smc.st_integral = 0.0f;
}

/**
 * @brief 只清空两个积分项（保留其他状态）。
 *
 * 原函数名拼写为 Integval（少一个 r），为兼容旧调用保留；
 * 如果愿意，也可以在调用处改名为 Integral。
 *
 * @param self 控制器对象
 */
void cSMC_Integval_Clear(cSMC *self)
{
    if (self == NULL) {
        return;
    }

    self->smc.error.v_error_integral = 0.0f;
    self->smc.error.p_error_integral = 0.0f;
}

/**
 * @brief 计算控制输出。
 *
 * 调用顺序必须是：
 *   1. cSMC_ErrorUpdatePosition() / cSMC_ErrorUpdateVelocity()
 *   2. cSMC_SmcCalculate()
 *
 * @param self 控制器对象
 * @return 控制输出 u（同时写入 self->smc.u）
 */
float cSMC_SmcCalculate(cSMC *self)
{
    float u = 0.0f;
    float fun = 0.0f;

    if (self == NULL) {
        return 0.0f;
    }

    switch (self->smc.flag) {
    case EXPONENT:
        /* 位置误差进入死区：直接输出 0 */
        if (fabsf(self->smc.error.p_error) < self->smc.error.pos_error_eps) {
            self->smc.error.p_error = 0.0f;
            self->smc.u = 0.0f;
            return 0.0f;
        }

        /* 线性滑模面：s = c*e + ė */
        self->smc.s = self->smc.param.c * self->smc.error.p_error
                      + self->smc.error.v_error;

        fun = cSMC_Switching(self, self->smc.s);

        /* 指数趋近律：u = J*(-c*ė - K*s - ε*sat(s)) */
        u = self->smc.param.J
            * ((-self->smc.param.c * self->smc.error.v_error)
               - self->smc.param.K * self->smc.s
               - self->smc.param.epsilon * fun);
        break;

    case POWER:
        if (fabsf(self->smc.error.p_error) < self->smc.error.pos_error_eps) {
            self->smc.error.p_error = 0.0f;
            self->smc.u = 0.0f;
            return 0.0f;
        }

        /* 线性滑模面：s = c*e + ė */
        self->smc.s = self->smc.param.c * self->smc.error.p_error
                      + self->smc.error.v_error;

        fun = cSMC_Switching(self, self->smc.s);

        /* 幂次趋近律：u = J*(-c*ė - K*s - K*|s|^ε*sat(s))
         * 注意：这里的 epsilon 是幂次指数，不是切换增益。 */
        u = self->smc.param.J
            * ((-self->smc.param.c * self->smc.error.v_error)
               - self->smc.param.K * self->smc.s
               - self->smc.param.K
                     * powf(fabsf(self->smc.s), self->smc.param.epsilon)
                     * fun);
        break;

    case TSMC: {
        float pos_pow;

        if (fabsf(self->smc.error.p_error) < self->smc.error.pos_error_eps) {
            self->smc.error.p_error = 0.0f;
            self->smc.u = 0.0f;
            return 0.0f;
        }

        /* 终端项：|e|^(q/p)，再按 e 的符号取正负 */
        pos_pow = powf(fabsf(self->smc.error.p_error),
                       self->smc.param.q / self->smc.param.p);
        if (self->smc.error.p_error <= 0.0f) {
            pos_pow = -pos_pow;
        }

        /* 终端滑模面：s = β*|e|^(q/p)*sign(e) + ė */
        self->smc.s = self->smc.param.beta * pos_pow
                      + self->smc.error.v_error;

        fun = cSMC_Switching(self, self->smc.s);

        /* 控制律含分数幂项；p_error==0 时避免除零，直接给 0 */
        if (self->smc.error.p_error != 0.0f) {
            u = self->smc.param.J
                * (self->smc.error.tar_differential_second
                   - self->smc.param.K * self->smc.s
                   - self->smc.param.epsilon * fun
                   - self->smc.error.v_error
                         * ((self->smc.param.q * self->smc.param.beta) * pos_pow)
                         / (self->smc.param.p * self->smc.error.p_error));
        } else {
            u = 0.0f;
        }
        break;
    }

    case FTSMC: {
        float e;
        float de;
        float abs_e;
        float singular;

        if (fabsf(self->smc.error.p_error) < self->smc.error.pos_error_eps) {
            self->smc.error.p_error = 0.0f;
            self->smc.u = 0.0f;
            return 0.0f;
        }

        e = self->smc.error.p_error;
        de = self->smc.error.v_error;
        abs_e = fabsf(e);

        /* FTSMC 滑模面：s = ė + αe + β|e|^γ sign(e)，0<γ<1 */
        self->smc.s = de
                      + self->smc.param.alpha * e
                      + self->smc.param.beta
                            * powf(abs_e, self->smc.param.gamma1)
                            * cSMC_Signal(e);

        fun = cSMC_Switching(self, self->smc.s);

        /* u = J*(θ̈d - αė - βγ|e|^(γ-1)ė - K*s - ε*sat(s))
         * e=0 时 |e|^(γ-1) 奇异，这里直接给 0，避免 NaN。
         * FTSMC 本身是奇异的；实机建议用 NFTSMC。 */
        if (e != 0.0f) {
            singular = self->smc.param.beta * self->smc.param.gamma1
                       * powf(abs_e, self->smc.param.gamma1 - 1.0f)
                       * de;

            u = self->smc.param.J
                * (self->smc.error.tar_differential_second
                   - self->smc.param.alpha * de
                   - singular
                   - self->smc.param.K * self->smc.s
                   - self->smc.param.epsilon * fun);
        } else {
            u = 0.0f;
        }
        break;
    }

    case VELSMC:
        /* 速度环比例积分滑模面：s = (ω-ω_d) + c*∫(ω-ω_d)dt */
        self->smc.s = self->smc.error.v_error
                      + self->smc.param.c * self->smc.error.v_error_integral;

        fun = cSMC_Switching(self, self->smc.s);

        /* u = J*(ω̇_d - c*ė - K*s - ε*sat(s)) */
        u = self->smc.param.J
            * (self->smc.error.tar_differential
               - (self->smc.param.c * self->smc.error.v_error)
               - self->smc.param.K * self->smc.s
               - self->smc.param.epsilon * fun);
        break;

    case EISMC:
        if (fabsf(self->smc.error.p_error) < self->smc.error.pos_error_eps) {
            self->smc.error.p_error = 0.0f;
            self->smc.u = 0.0f;
            return 0.0f;
        }

        /* 比例积分滑模面：s = c1*e + ė + c2*∫e dt */
        self->smc.s = self->smc.param.c1 * self->smc.error.p_error
                      + self->smc.error.v_error
                      + self->smc.param.c2 * self->smc.error.p_error_integral;

        fun = cSMC_Switching(self, self->smc.s);

        /* u = J*(-c1*ė - c2*e - K*s - ε*sat(s)) */
        u = self->smc.param.J
            * ((-self->smc.param.c1 * self->smc.error.v_error)
               - self->smc.param.c2 * self->smc.error.p_error
               - self->smc.param.K * self->smc.s
               - self->smc.param.epsilon * fun);
        break;

    case SUPERTWISTING: {
        float sgn;
        float v_limit;
        float k2_eff;

        /* 死区内冻结积分并输出 J*v：v 里存的是重力/摩擦等常值扰动的估计，
         * 清零或输出 0 会让 Pitch 掉头。 */
        if (fabsf(self->smc.error.p_error) < self->smc.error.pos_error_eps) {
            self->smc.error.p_error = 0.0f;
            u = self->smc.param.J * self->smc.st_integral;
            break;
        }

        /* 线性滑模面：s = c*e + ė */
        self->smc.s = self->smc.param.c * self->smc.error.p_error
                      + self->smc.error.v_error;

        /* 用可选的切换函数代替 sign，去掉 s=0 处的硬切换 */
        sgn = cSMC_Switching(self, self->smc.s);

        /* 超螺旋积分状态：v̇ = -k2_eff*G(s)
         * k2_eff 按位置误差 |e| 调度：
         *   |e| <= NEAR_E：k2 * NEAR_SCALE（近处积分慢，压静态抖动）
         *   |e| >= FAR_E ：k2（远处积分快，快速建立重力/摩擦补偿）
         * 中间线性过渡。
         * 先更新 v，再算 u，等价于一阶显式欧拉。 */
        {
            float abs_e = fabsf(self->smc.error.p_error);

            if (abs_e >= SMC_ST_K2_FAR_E) {
                k2_eff = self->smc.param.k2;
            } else if (abs_e <= SMC_ST_K2_NEAR_E) {
                k2_eff = self->smc.param.k2 * SMC_ST_K2_NEAR_SCALE;
            } else {
                float ratio = (abs_e - SMC_ST_K2_NEAR_E)
                              / (SMC_ST_K2_FAR_E - SMC_ST_K2_NEAR_E);
                k2_eff = self->smc.param.k2
                         * (SMC_ST_K2_NEAR_SCALE
                            + (1.0f - SMC_ST_K2_NEAR_SCALE) * ratio);
            }
        }

        self->smc.st_integral +=
            -k2_eff * sgn * SAMPLE_PERIOD;

        /* 防止积分项无限累积。
         * u 中 v 的贡献是 J*v，所以把 v 限在 ±u_max/|J|，
         * 保证 J*v 不会单独超过输出限幅。 */
        v_limit = (self->smc.param.J != 0.0f)
                      ? (self->smc.u_max / fabsf(self->smc.param.J))
                      : self->smc.u_max;
        if (self->smc.st_integral > v_limit) {
            self->smc.st_integral = v_limit;
        }
        if (self->smc.st_integral < -v_limit) {
            self->smc.st_integral = -v_limit;
        }

        /* u = J*( -c*ė - K*s - k1*|s|^(1/2)*G(s) + v ) */
        u = self->smc.param.J
            * ((-self->smc.param.c * self->smc.error.v_error)
               - self->smc.param.K * self->smc.s
               - self->smc.param.k1
                     * sqrtf(fabsf(self->smc.s)) * sgn
               + self->smc.st_integral);
        break;
    }

    case NFTSMC: {
        float e;
        float de;
        float abs_e;
        float abs_de;
        float frac;

        if (fabsf(self->smc.error.p_error) < self->smc.error.pos_error_eps) {
            self->smc.error.p_error = 0.0f;
            self->smc.u = 0.0f;
            return 0.0f;
        }

        e = self->smc.error.p_error;
        de = self->smc.error.v_error;
        abs_e = fabsf(e);
        abs_de = fabsf(de);

        /* 滑模面：s = e + α|e|^γ1 sign(e) + β|ė|^γ2 sign(ė) */
        self->smc.s = e
                      + self->smc.param.alpha
                            * powf(abs_e, self->smc.param.gamma1)
                            * cSMC_Signal(e)
                      + self->smc.param.beta
                            * powf(abs_de, self->smc.param.gamma2)
                            * cSMC_Signal(de);

        fun = cSMC_Switching(self, self->smc.s);

        /* 分数幂项：
         * (1/(βγ2)) |ė|^(2-γ2) sign(ė) (1 + α γ1 |e|^(γ1-1))
         * 因为 1<γ2<2、γ1>1，这一项在 ė=0、e=0 处都是有限的。 */
        frac = (1.0f / (self->smc.param.beta * self->smc.param.gamma2))
               * powf(abs_de, 2.0f - self->smc.param.gamma2)
               * cSMC_Signal(de)
               * (1.0f
                  + self->smc.param.alpha * self->smc.param.gamma1
                        * powf(abs_e, self->smc.param.gamma1 - 1.0f));

        /* u = J*(θ̈d - frac - K1*sat(s) - K2*s) */
        u = self->smc.param.J
            * (self->smc.error.tar_differential_second
               - frac
               - self->smc.param.K1 * fun
               - self->smc.param.K2 * self->smc.s);
        break;
    }

    case VEL_SUPERTWISTING: {
        float sgn;
        float sqrt_s_term;
        float u_unsat;
        float dv;
        float du_v;
        float v_limit;

        /* 死区内冻结积分并输出 J*v，维持对常值风阻/摩擦的补偿 */
        if (self->smc.error.vol_error_eps > 0.0f &&
            fabsf(self->smc.error.v_error) < self->smc.error.vol_error_eps) {
            self->smc.s = 0.0f;
            u = self->smc.param.J * self->smc.st_integral;
            break;
        }

        /* 速度环滑模面：s = ω - ω_d */
        self->smc.s = self->smc.error.v_error;

        /* 切换函数 G(s)，推荐使用 SWITCH_SIGMOID 抑制空转抖振 */
        sgn = cSMC_Switching(self, self->smc.s);
        sqrt_s_term = self->smc.param.k1 * sqrtf(fabsf(self->smc.s)) * sgn;

        /* 先用当前积分计算预输出，做条件积分抗饱和（Anti-windup），
         * 避免摩擦轮从 0 阶跃启动到目标转速时积分积爆造成超调。 */
        u_unsat = self->smc.param.J
                  * (-self->smc.param.K * self->smc.s
                     - sqrt_s_term
                     + self->smc.st_integral);

        dv = -self->smc.param.k2 * sgn * SAMPLE_PERIOD;
        du_v = self->smc.param.J * dv;

        if (!((u_unsat >= self->smc.u_max && du_v > 0.0f) ||
              (u_unsat <= -self->smc.u_max && du_v < 0.0f))) {
            self->smc.st_integral += dv;
        }

        /* 限制积分项上限，保证 J*v 不超过输出限幅 */
        v_limit = (self->smc.param.J != 0.0f)
                      ? (self->smc.u_max / fabsf(self->smc.param.J))
                      : self->smc.u_max;
        if (self->smc.st_integral > v_limit) {
            self->smc.st_integral = v_limit;
        }
        if (self->smc.st_integral < -v_limit) {
            self->smc.st_integral = -v_limit;
        }

        /* u = J*( -K*s - k1*|s|^(1/2)*G(s) + v ) */
        u = self->smc.param.J
            * (-self->smc.param.K * self->smc.s
               - sqrt_s_term
               + self->smc.st_integral);
        break;
    }

    default:
        /* 非法模式：输出 0，避免使用未初始化参数 */
        u = 0.0f;
        break;
    }

    /* 记录上一拍误差（调试/记录用） */
    self->smc.error.error_last = self->smc.error.p_error;

    /* 输出限幅 */
    if (u > self->smc.u_max) {
        u = self->smc.u_max;
    }
    if (u < -self->smc.u_max) {
        u = -self->smc.u_max;
    }

    self->smc.u = u;
    return u;
}

/**
 * @brief 读取上一次计算的控制输出。
 * @param self 控制器对象
 * @return 上一次的 u；self 为 NULL 时返回 0
 */
float cSMC_Out(const cSMC *self)
{
    if (self == NULL) {
        return 0.0f;
    }
    return self->smc.u;
}

/**
 * @brief 直接设置输出（调试用）。
 * @param self 控制器对象
 * @param out  要写入的输出值
 */
void cSMC_SetOut(cSMC *self, float out)
{
    if (self == NULL) {
        return;
    }
    self->smc.u = out;
}

/**
 * @brief 获取只读的控制器状态指针（调试用）。
 * @param self 控制器对象
 * @return 指向内部 Sliding 的指针；self 为 NULL 时返回 NULL
 */
const Sliding *cSMC_GetSmc(const cSMC *self)
{
    if (self == NULL) {
        return NULL;
    }
    return &self->smc;
}
