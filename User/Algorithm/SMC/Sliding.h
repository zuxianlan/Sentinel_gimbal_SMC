/**
 * @file    Sliding.h
 * @brief   滑模控制器（SMC）C 语言接口
 *
 * 本文件由原 Sliding.hpp / Sliding.cpp 移植而来，原文件保持不变。
 * 编码：UTF-8（中文注释）。
 *
 * 移植说明：
 *  1. C++ 的 class cSMC 改为 struct cSMC + cSMC_* 函数；
 *     每个函数第一个参数都是 cSMC *self，调用方式类似：
 *         cSMC smc;
 *         cSMC_Init(&smc, SWITCH_SAT, 0.0f);
 *         cSMC_SetParamEISMC(&smc, ...);
 *         cSMC_ErrorUpdatePosition(&smc, target, pos, vol);
 *         u = cSMC_SmcCalculate(&smc);
 *  2. C 不支持函数重载，原来的 3 个 SetParam 和 2 个 ErrorUpdate 改为：
 *         SetParam(J,K,c,eps,limit,u_max,flag,eps_pos)
 *             -> cSMC_SetParam(...)         适用 EXPONENT / POWER / VELSMC
 *         SetParam(J,K,p,q,beta,eps,limit,u_max,flag,eps_pos)
 *             -> cSMC_SetParamTSMC(...)    适用 TSMC
 *         SetParam(J,alpha,beta,gamma,K,eps,limit,u_max,eps_pos)
 *             -> cSMC_SetParamFTSMC(...)    适用 FTSMC
 *         SetParam(J,K,c1,c2,eps,limit,u_max,flag,eps_pos)
 *             -> cSMC_SetParamEISMC(...)    适用 EISMC
 *         ErrorUpdate(target,pos,vol)
 *             -> cSMC_ErrorUpdatePosition(...)
 *         ErrorUpdate(target,vol)
 *             -> cSMC_ErrorUpdateVelocity(...)
 *  3. std::abs / std::pow 改为 fabsf / powf（<math.h>）。
 *  4. const Sliding &getSmc() 改为 const Sliding *cSMC_GetSmc()。
 *  5. 原 hpp 中的 "DebugC.h" 在本模块中没有被使用，C 版本不再包含；
 *     如果工程需要调试宏，可自行加回。
 *  6. 新增抖振抑制功能：
 *     - SwitchFunc::SWITCH_SIGMOID：sigmoid 切换函数；
 *     - Rmode::SUPERTWISTING：二阶超螺旋滑模；
 *     - Rmode::NFTSMC：非奇异快速终端滑模；
 *     - cSMC_SetSwitchFunc(...) / cSMC_SetParamSuperTwisting(...) /
 *       cSMC_SetParamNFTSMC(...)。
 *
 * 注意：
 *  - SAMPLE_PERIOD 必须与实际调用周期一致（当前云台环为 1 ms）。
 *  - u_max 为 0 时输出会被限幅到 0，使用前必须通过 SetParam 设置。
 *  - epsilon 在不同模式下含义不同，详见 SlidingParam.epsilon 注释。
 */
#ifndef SLIDING_H
#define SLIDING_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================ 编译期配置 ============================ */

/** 控制周期，单位 s。云台控制环为 1 ms；差分会用它，必须与实际调用周期一致。 */
#define SAMPLE_PERIOD 0.001f

/** 速度误差积分限幅值（原 C++ 代码定义但未使用；供调用者做 anti-windup）。 */
#define V_EORROR_INTEGRAL_MAX 2000.0f

/** 位置误差积分限幅值（原 C++ 代码定义但未使用；Pitch 建议启用）。 */
#define P_EORROR_INTEGRAL_MAX 2000.0f

/* ============================ 控制器类型 ============================ */

/**
 * @brief 滑模控制器类型（选择“滑模面 + 趋近律”的组合）。
 *
 * 枚举顺序与 SmcCalculate() 里的 switch 分支一一对应，
 * 不要随意调整顺序；新增类型时记得同步 switch。
 */
typedef enum {
    /**
     * @brief 线性滑模面 + 指数趋近律（位置环）。
     *
     * 滑模面：s = c*e + ė
     * 控制律：u = J * ( -c*ė - K*s - ε*sat(s) )
     * 适用：Yaw 位置控制（README 推荐）。
     * 使用参数：c、K、epsilon；不使用 c1/c2/p/q/beta。
     */
    EXPONENT,

    /**
     * @brief 线性滑模面 + 幂次趋近律（位置环）。
     *
     * 滑模面：s = c*e + ė
     * 控制律：u = J * ( -c*ė - K*s - K*|s|^ε*sat(s) )
     * 适用：Yaw 位置控制（README 较推荐）。
     * 注意：此模式下的 epsilon 是幂次指数 α（0<α<1），不是切换增益。
     * 使用参数：c、K、epsilon。
     */
    POWER,

    /**
     * @brief 速度环滑模（比例积分滑模面 + 指数趋近律）。
     *
     * 滑模面：s = (ω-ω_d) + c*∫(ω-ω_d)dt
     * 控制律：u = J * ( ω̇_d - c*(ω-ω_d) - K*s - ε*sat(s) )
     * 适用：摩擦轮、底盘电机等速度控制（README 推荐）。
     * 使用参数：c、K、epsilon。
     */
    VELSMC,

    /**
     * @brief 积分滑模位置控制（比例积分滑模面 + 指数趋近律）。
     *
     * 滑模面：s = c1*e + ė + c2*∫e dt
     * 控制律：u = J * ( -c1*ė - c2*e - K*s - ε*sat(s) )
     * 积分项用于消除重力等常值扰动造成的稳态误差。
     * 适用：Pitch、拨弹轮（README 推荐）。
     * 使用参数：c1、c2、K、epsilon。
     */
    EISMC,

    /**
     * @brief 二阶超螺旋滑模（Super-Twisting SMC，位置环）。
     *
     * 滑模面：s = c*e + ė
     *
     * 控制律（带线性项的超螺旋）：
     *     u = J * ( -c*ė - K*s - k1*|s|^(1/2)*G(s) + v )
     *     v̇ = -k2*G(s)
     *
     * 其中 v 是超螺旋的积分状态（代码中的 st_integral），
     * G(s) 是 switch_func 选的切换函数（sign / sat / sigmoid）。
     *
     * 特点：
     *  - K*s 提供和 EXPONENT 相同的线性刚度/阻尼；
     *  - v 估计并抵消常值扰动（重力、摩擦），稳态时 J*v ≈ 扰动力矩；
     *  - G 用 sigmoid/sat 时 s=0 附近连续，抖振小。
     *
     * 适用：Pitch / Yaw 位置控制，抖振要求高的场合。
     * 使用参数：c、K、k1、k2；不使用 epsilon、c1/c2/p/q/beta。
     * 注意：k2 决定 v 的最大变化率 k2*J（Nm/s），太大会低频振荡；
     *       v 被限在 ±u_max/J，即 J*v 最多补偿 u_max 的力矩。
     */
    SUPERTWISTING,

    /**
     * @brief 终端滑模（Terminal SMC，TSMC）。
     *
     * 滑模面：
     *     s = β*|e|^(q/p)*sign(e) + ė
     *
     * 控制律含分数幂项 |e|^(q/p-1)，可有限时间收敛，
     * 但 e→0 时奇异；实际常用 NFTSMC。
     * 参数：p、q、beta、K、epsilon；要求 p>q>0，且 p、q 为正奇数。
     */
    TSMC,

    /**
     * @brief 快速终端滑模（Fast Terminal SMC，FTSMC）。
     *
     * 滑模面：
     *     s = ė + αe + β*|e|^γ*sign(e),  0<γ<1
     *
     * 控制律：
     *     u = J*(θ̈d - αė - βγ|e|^(γ-1)ė - K*s - ε*sat(s))
     *
     * 特点：线性项管远处、终端项管近处；
     * 但 e→0 时 |e|^(γ-1) 奇异，实际建议用 NFTSMC。
     * 参数：alpha、beta、gamma1、K、epsilon。
     */
    FTSMC,

    /**
     * @brief 非奇异快速终端滑模（NFTSMC，位置环）。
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
     * 非奇异条件：
     *     1 < γ2 < 2  -> |ė|^(2-γ2) 在 ė=0 处有限，不出现负幂次；
     *     γ1 > 1      -> |e|^(γ1-1) 在 e=0 处有限；
     *     α>0, β>0, K1>0, K2>0。
     *
     * 特点：
     *  - 保留终端滑模的有限时间收敛；
     *  - 用 |ė|^γ2 代替 ė 的分数幂，避免 e→0 时的奇异；
     *  - α 项在远离原点时提供额外加速。
     *
     * 适用：需要有限时间、较强抗扰的位置环。
     * 使用参数：α、γ1、β、γ2、K1、K2、epsilon、limit、u_max、pos_esp。
     */
    NFTSMC,

    /**
     * @brief 速度环超螺旋滑模（Velocity Super-Twisting SMC）。
     *
     * 滑模面：s = ω - ω_d
     *
     * 控制律（带线性项与抗饱和条件积分的速度环超螺旋）：
     *     u = J * ( -K*s - k1*|s|^(1/2)*G(s) + v )
     *     v̇ = -k2*G(s)   （输出未朝同方向饱和时才积分，防阶跃启动超调）
     *
     * 其中 v 是超螺旋积分状态（st_integral），在线估计风阻、摩擦等负载扰动；
     * G(s) 由 switch_func 选择（摩擦轮推荐 SWITCH_SIGMOID）。
     *
     * 适用：摩擦轮等一阶速度环控制。
     * 使用参数：J、K、k1、k2、u_max、vol_eps。
     */
    VEL_SUPERTWISTING
} Rmode;

/**
 * @brief 抖振抑制用的切换函数类型。
 *
 * 三种切换函数都用来代替理想 sign(s)：
 *
 *  1. SWITCH_SAT（默认，饱和函数）
 *     Sat(s) = s/epsilon,  |s/epsilon| <= limit
 *              sign(s),    otherwise
 *     特点：分段线性，简单；边界层内是准滑模，稳态误差与 epsilon、limit 有关。
 *
 *  2. SWITCH_SIGMOID（sigmoid 函数）
 *     G(s) = (1 - exp(-a*s)) / (1 + exp(-a*s)) = tanh(a*s/2),  a>0
 *     特点：过原点的连续光滑函数；s 远离 0 时趋近 ±1，s 在 0 附近时近似线性。
 *     a 越大越接近 sign（抖振大、误差小）；a 越小越平滑（抖振小、误差大）。
 *
 *  3. SWITCH_SIGN（纯符号函数）
 *     sign(s)
 *     特点：理想滑模，抖振最大；主要用于对比/调试，不建议实机使用。
 */
typedef enum {
    SWITCH_SAT = 0,  /**< 饱和函数（默认） */
    SWITCH_SIGMOID,  /**< sigmoid 函数 G(s)=(1-e^(-a*s))/(1+e^(-a*s)) */
    SWITCH_SIGN      /**< 纯符号函数 sign(s) */
} SwitchFunc;

/* ============================ 数据结构 ============================ */

/**
 * @brief 误差与状态缓存。
 */
typedef struct {
    float tar_now;                 /**< 当前目标值 */
    float tar_last;                /**< 上一次目标值，用于差分求导 */
    float tar_differential;        /**< 目标值一阶导（差分） */
    float tar_differential_last;   /**< 上一次目标值一阶导 */
    float tar_differential_second; /**< 目标值二阶导（差分） */
    float pos_get;                 /**< 当前实际位置（原 C++ 版本未赋值，C 版本在更新时补上） */
    float vol_get;                 /**< 当前实际速度（原 C++ 版本未赋值，C 版本在更新时补上） */
    float p_error;                 /**< 位置误差 e = 实际位置 - 目标值 */
    float v_error;                 /**< 速度误差 ė = 实际速度 - 目标一阶导 */
    float p_error_integral;        /**< 位置误差积分 ∫e dt */
    float v_error_integral;        /**< 速度误差积分 ∫(ω-ω_d)dt */
    float pos_error_eps;           /**< 位置误差死区：|e| 小于该值时输出 0 */
    float vol_error_eps;           /**< 速度误差死区（预留，当前实现未使用） */
    float error_last;              /**< 上一次位置误差（调试/记录用） */
} RError;

/**
 * @brief 滑模控制器参数。
 */
typedef struct {
    float J;       /**< 等效转动惯量（已把 Kt 并入）；控制律中的 J */
    float K;       /**< 趋近律增益（指数项系数） */
    float c;       /**< 线性滑模面系数：EXPONENT/POWER 的 s=c*e+ė；VELSMC 的积分系数 */
    float c1;      /**< EISMC 滑模面比例系数 */
    float c2;      /**< EISMC 滑模面积分系数 */
    float p;       /**< TSMC 参数：正奇数，p>q */
    float q;       /**< TSMC 参数：正奇数 */
    float beta;    /**< TSMC/FTSMC/NFTSMC 参数：终端项系数，>0 */
    float alpha;   /**< FTSMC/NFTSMC 参数：快速终端项系数 α>0 */
    float gamma1;  /**< FTSMC 参数：γ，0<γ<1；NFTSMC 参数：γ1>1 */
    float gamma2;  /**< NFTSMC 参数：|ė| 的幂次，1<γ2<2 */
    float K1;      /**< NFTSMC 参数：sign(s) 项增益，>0 */
    float K2;      /**< NFTSMC 参数：s 项增益，>0 */
    float epsilon; /**< 切换增益/幂次：
                        - EXPONENT / VELSMC / EISMC：切换增益 ε；
                        - POWER：幂次指数 α（0<α<1）；
                        - TSMC / FTSMC / NFTSMC：切换增益 ε。 */
    float k1;        /**< 超螺旋第一增益（|s|^(1/2) 项），SUPERTWISTING 使用 */
    float k2;        /**< 超螺旋第二增益（积分项），SUPERTWISTING 使用 */
    float sigmoid_a; /**< sigmoid 斜率 a>0；SWITCH_SIGMOID 时使用 */
} SlidingParam;

/**
 * @brief 控制器运行状态。
 */
typedef struct {
    float u;                 /**< 控制器输出（电流/力矩指令） */
    float s;                 /**< 当前滑模变量 s */
    SlidingParam param;      /**< 当前参数 */
    SlidingParam param_last; /**< 上一次参数，用于参数切换时积分连续化 */
    RError error;            /**< 误差与状态缓存 */
    float u_max;             /**< 输出限幅：u ∈ [-u_max, +u_max]；为 0 时输出被限到 0 */
    Rmode flag;              /**< 当前控制器类型 */
    SwitchFunc switch_func;  /**< 切换函数类型，默认 SWITCH_SAT */
    float limit;             /**< 饱和函数 Sat 的线性区边界（归一化后的 limit） */
    float st_integral;       /**< 超螺旋积分状态 v（SUPERTWISTING 模式使用） */
} Sliding;

/**
 * @brief C 版本的控制器对象（替代原 C++ 的 class cSMC）。
 *
 * 使用方式：
 *     cSMC smc;
 *     cSMC_Init(&smc, SWITCH_SAT, 0.0f);
 *     cSMC_SetParamEISMC(&smc, ...);
 *     ...
 */
typedef struct {
    Sliding smc; /**< 控制器全部状态 */
} cSMC;

/* ============================ 接口函数 ============================ */

/**
 * @brief 初始化控制器：清零全部状态，flag 默认 EXPONENT，切换函数由 func 选择。
 * @param self 控制器对象
 * @param func 切换函数：SWITCH_SAT / SWITCH_SIGMOID / SWITCH_SIGN
 * @param a    sigmoid 斜率 a>0；SWITCH_SIGMOID 时使用，其他切换函数忽略
 */
void cSMC_Init(cSMC *self, SwitchFunc func, float a);

/**
 * @brief 设置 EXPONENT / POWER / VELSMC 参数。
 * @param J        等效转动惯量
 * @param K        趋近律增益
 * @param c        线性滑模面系数（VELSMC 时为积分系数）
 * @param epsilon  切换增益（POWER 模式下为幂次指数）
 * @param limit    饱和函数线性区边界
 * @param u_max    输出限幅
 * @param flag     必须是 EXPONENT、POWER 或 VELSMC 之一
 * @param pos_esp  位置误差死区
 * @note  TSMC 用 cSMC_SetParamTSMC，FTSMC 用 cSMC_SetParamFTSMC，
 *        EISMC 用 cSMC_SetParamEISMC，超螺旋用 cSMC_SetParamSuperTwisting，
 *        NFTSMC 用 cSMC_SetParamNFTSMC；不要用本函数设置它们。
 */
void cSMC_SetParam(cSMC *self, float J, float K, float c, float epsilon,
                   float limit, float u_max, Rmode flag, float pos_esp);

/**
 * @brief 设置 TSMC（终端滑模）参数。
 * @param J        等效转动惯量
 * @param K        趋近律增益
 * @param p        正奇数，p>q
 * @param q        正奇数
 * @param beta     终端项系数，>0
 * @param epsilon  切换增益
 * @param limit    饱和函数线性区边界
 * @param u_max    输出限幅
 * @param flag     建议传 TSMC
 * @param pos_esp  位置误差死区
 */
void cSMC_SetParamTSMC(cSMC *self, float J, float K, float p, float q,
                        float beta, float epsilon, float limit, float u_max,
                        Rmode flag, float pos_esp);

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
                        float K, float epsilon, float limit, float u_max, float pos_esp);

/**
 * @brief 设置 EISMC 参数。
 * @param J        等效转动惯量
 * @param K        趋近律增益
 * @param c1       滑模面比例系数
 * @param c2       滑模面积分系数
 * @param epsilon  切换增益
 * @param limit    饱和函数线性区边界
 * @param u_max    输出限幅
 * @param flag     建议传 EISMC
 * @param pos_esp  位置误差死区
 */
void cSMC_SetParamEISMC(cSMC *self, float J, float K, float c1, float c2,
                        float epsilon, float limit, float u_max,
                        Rmode flag, float pos_esp);

/**
 * @brief 设置超螺旋滑模（SUPERTWISTING）参数。
 *
 * 滑模面：s = c*e + ė
 * 控制律（带线性项的超螺旋）：
 *     u = J * ( -c*ė - K*s - k1*|s|^(1/2)*G(s) + v )
 *     v̇ = -k2*G(s)
 * G(s) 由 cSMC_Init / cSMC_SetSwitchFunc 选择。
 *
 * @param J       等效转动惯量
 * @param c       滑模面系数
 * @param K       线性趋近项增益（>=0）
 * @param k1      超螺旋第一增益（>=0）
 * @param k2      超螺旋第二增益（>=0）
 * @param u_max   输出限幅
 * @param pos_esp 位置误差死区（死区内冻结 v 并输出 J*v）
 */
void cSMC_SetParamSuperTwisting(cSMC *self, float J, float c, float K,
                                float k1, float k2, float u_max,
                                float pos_esp);

/**
 * @brief 设置速度环超螺旋滑模（VEL_SUPERTWISTING）参数。
 *
 * 滑模面：s = ω - ω_d
 * 控制律：
 *     u = J * ( -K*s - k1*|s|^(1/2)*G(s) + v )
 *     v̇ = -k2*G(s)  （带抗饱和条件积分）
 * G(s) 由 cSMC_Init / cSMC_SetSwitchFunc 选择。
 *
 * @param self    控制器对象
 * @param J       等效转动惯量（含 1/Kt 折算，使 u 直接对应目标电流/力矩）
 * @param K       线性趋近项增益（>=0）
 * @param k1      超螺旋第一增益（|s|^(1/2) 项，>=0）
 * @param k2      超螺旋第二增益（积分扰动估计项，>=0）
 * @param u_max   输出限幅
 * @param vol_eps 速度误差死区（死区内冻结 v 并输出 J*v，一般填 0）
 */
void cSMC_SetParamVelSuperTwisting(cSMC *self, float J, float K,
                                   float k1, float k2, float u_max,
                                   float vol_eps);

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
                         float epsilon, float limit, float u_max, float pos_esp);

/**
 * @brief 选择切换函数（饱和 / sigmoid / 纯符号）。
 *
 * @param func SWITCH_SAT、SWITCH_SIGMOID 或 SWITCH_SIGN
 * @param a    sigmoid 斜率 a>0；仅 SWITCH_SIGMOID 使用，其他模式忽略
 *
 * 例：
 *     cSMC_SetSwitchFunc(&smc, SWITCH_SIGMOID, 8.0f);
 */
void cSMC_SetSwitchFunc(cSMC *self, SwitchFunc func, float a);

/**
 * @brief 位置环误差更新（每 SAMPLE_PERIOD 调用一次）。
 * @param target  目标位置
 * @param pos_now 当前实际位置
 * @param vol_now 当前实际速度
 */
void cSMC_ErrorUpdatePosition(cSMC *self, float target, float pos_now, float vol_now);

/**
 * @brief 位置环误差更新（带目标速度前馈）。
 *
 * 与 cSMC_ErrorUpdatePosition() 的区别：
 *  - 目标速度不再用差分，而是直接由 target_vol 给出；
 *  - 内部仍按 p_error = pos_now - target、v_error = vol_now - target_vol 计算。
 *
 * @param self       控制器对象
 * @param target     目标位置
 * @param pos_now    当前实际位置
 * @param vol_now    当前实际速度
 * @param target_vol 目标速度（前馈）
 */
void cSMC_ErrorUpdatePositionWithFeedforward(cSMC *self, float target, float pos_now,
                                             float vol_now, float target_vol);

/**
 * @brief 速度环误差更新（每 SAMPLE_PERIOD 调用一次）。
 * @param target  目标速度
 * @param vol_now 当前实际速度
 */
void cSMC_ErrorUpdateVelocity(cSMC *self, float target, float vol_now);

/**
 * @brief 清空运行状态（保留 param 参数）。
 */
void cSMC_Clear(cSMC *self);

/**
 * @brief 只清空两个积分项（原函数名拼写为 Integval，保留以兼容旧调用）。
 */
void cSMC_Integval_Clear(cSMC *self);

/**
 * @brief 计算控制输出。
 * @return 控制输出 u；同时更新 self->smc.u。
 * @note 必须先调用 ErrorUpdate，再调用本函数。
 */
float cSMC_SmcCalculate(cSMC *self);

/**
 * @brief 读取上一次计算的控制输出。
 */
float cSMC_Out(const cSMC *self);

/**
 * @brief 直接设置输出（调试用）。
 */
void cSMC_SetOut(cSMC *self, float out);

/**
 * @brief 获取只读的控制器状态指针（调试用）。
 */
const Sliding *cSMC_GetSmc(const cSMC *self);

#ifdef __cplusplus
}
#endif

#endif /* SLIDING_H */
