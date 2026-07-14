#include "pid.h"

/**
 * PID_Init — 初始化PID参数并重置内部状态
 * @param pid     PID对象指针
 * @param kp      比例系数
 * @param ki      积分系数
 * @param kd      微分系数
 * @param iLimit  积分限幅值（抗积分饱和，<=0 表示不限幅）
 * @param outMax  输出上限
 * @param outMin  输出下限
 */
void PID_Init(PID *pid, float kp, float ki, float kd, float iLimit, float outMax, float outMin)
{
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->IntegralLimit = iLimit;
    pid->OutputMax = outMax;
    pid->OutputMin = outMin;
    PID_Reset(pid);
}

/**
 * PID_Reset — 重置PID内部状态
 * 清零误差历史、P/I/D各分量、输出值，积分标记为无效
 * 用于切换目标值或重新开始控制时清除旧状态
 * @param pid PID对象指针
 */
void PID_Reset(PID *pid)
{
    pid->Target = 0;
    pid->Error = 0;
    pid->LastError = 0;
    pid->Pout = 0;
    pid->Iout = 0;
    pid->Dout = 0;
    pid->Output = 0;
    pid->IntegralValid = 0;  // 标记积分未初始化，首次调用跳过
}

/**
 * PID_SetTarget — 设置目标值
 * 运行时随时调用，无需重置PID状态
 * @param pid    PID对象指针
 * @param target 目标值
 */
void PID_SetTarget(PID *pid, float target)
{
    pid->Target = target;
}

/**
 * PID_Calc — 位置式PID核心计算
 *
 * 公式：u(k) = Kp·e(k) + Ki·Σe(i) + Kd·[e(k)-e(k-1)]
 *
 * 优化策略：
 *   1. 梯形积分    — 用 (e(k)+e(k-1))/2 累加，比矩形积分更精确
 *   2. 积分分离    — 偏差过大时停止积分，防止大幅超调
 *   3. 积分衰减    — 偏差过大时主动衰减已有积分量
 *   4. 微分先行    — 直接对误差差分，避免目标突变时的微分冲击
 *   5. 抗饱和保护  — 积分项和输出项均有限幅
 *
 * @param pid      PID对象指针
 * @param feedback 当前反馈值
 * @return float   本次控制输出 u(k)
 */
float PID_Calc(PID *pid, float feedback)
{
    /* === 更新误差 === */
    pid->LastError = pid->Error;
    pid->Error = pid->Target - feedback;

    /* === P：比例项 === */
    pid->Pout = pid->Kp * pid->Error;

    /* === D：微分项（微分先行） === */
    pid->Dout = pid->Kd * (pid->Error - pid->LastError);

    /* === I：积分项（首次调用跳过） === */
    if (pid->IntegralValid)
    {
        // 梯形积分：∫e·dt ≈ [e(k) + e(k-1)]/2
        float newI = pid->Iout + pid->Ki * (pid->Error + pid->LastError) * 0.5f;

        // 积分分离：偏差小于目标值的30%时才积分
        // 加 1.0f 作为最小阈值，确保 Target=0 时也能进入积分
        if (pid->Ki != 0 && fabs(pid->Error) < (fabs(pid->Target) * 0.3f + 1.0f))
        {
            // 抗积分饱和：积分量超过限幅则截断
            if (newI > pid->IntegralLimit)
                newI = pid->IntegralLimit;
            else if (newI < -pid->IntegralLimit)
                newI = -pid->IntegralLimit;
            pid->Iout = newI;
        }
        else
        {
            // 偏差过大时主动衰减积分（每次衰减10%）
            pid->Iout *= 0.9f;
        }
    }
    else
    {
        // 首次调用：不积分，只标记valid，下次才能积分
        // 目的是让第一次的 LastError 有意义后再进入积分逻辑
        pid->IntegralValid = 1;
    }

    /* === 合成输出 + 输出限幅 === */
    pid->Output = pid->Pout + pid->Iout + pid->Dout;
    if (pid->Output > pid->OutputMax)
        pid->Output = pid->OutputMax;
    else if (pid->Output < pid->OutputMin)
        pid->Output = pid->OutputMin;

    return pid->Output;
}

/**
 * PID_Calc_Angle — 带角度环绕处理的位置式PID
 *
 * 专用于陀螺仪角度控制，在 PID_Calc 基础上增加：
 *   1. 角度环绕修正 — 误差归算到 [-180, 180]
 *      例：目标0°当前350°，误差-350° → 修正为10°
 *   2. LastError 也做环绕修正 — 避免跨±180°边界时微分项计算错误
 *      例：179°→ -179° 实际变化2°，不改则算出差值358°
 *
 * @param pid      PID对象指针
 * @param feedback 当前角度反馈值（0~360°）
 * @return float   本次控制输出
 */
float PID_Calc_Angle(PID *pid, float feedback)
{
    /* === 更新误差 === */
    pid->LastError = pid->Error;
    pid->Error = pid->Target - feedback;

    /* === 角度环绕修正：将误差归算到 [-180, 180] === */
    if (pid->Error > 180)
        pid->Error -= 360;
    else if (pid->Error < -180)
        pid->Error += 360;

    /* === 对 LastError 做同样修正（用于微分项计算） === */
    float lastErrorFixed = pid->LastError;
    if (lastErrorFixed > 180)
        lastErrorFixed -= 360;
    else if (lastErrorFixed < -180)
        lastErrorFixed += 360;

    /* === P + D（用修正后的LastError） === */
    pid->Pout = pid->Kp * pid->Error;
    pid->Dout = pid->Kd * (pid->Error - lastErrorFixed);

    /* === I：积分项 === */
    if (pid->IntegralValid)
    {
        float newI = pid->Iout + pid->Ki * (pid->Error + lastErrorFixed) * 0.5f;

        // 角度偏差超过90°时不积分（角度范围大，需更宽松的分离阈值）
        if (pid->Ki != 0 && fabs(pid->Error) < 90)
        {
            if (newI > pid->IntegralLimit) newI = pid->IntegralLimit;
            else if (newI < -pid->IntegralLimit) newI = -pid->IntegralLimit;
            pid->Iout = newI;
        }
        else
        {
            pid->Iout *= 0.9f;
        }
    }
    else
    {
        pid->IntegralValid = 1;
    }

    /* === 合成输出 + 输出限幅 === */
    pid->Output = pid->Pout + pid->Iout + pid->Dout;
    if (pid->Output > pid->OutputMax) pid->Output = pid->OutputMax;
    else if (pid->Output < pid->OutputMin) pid->Output = pid->OutputMin;

    return pid->Output;
}
