#include "pid_incremental.h"

/**
 * PID_Inc_Init — 初始化增量式PID参数并重置状态
 * @param pid     PID对象指针
 * @param kp      比例系数
 * @param ki      积分系数
 * @param kd      微分系数
 * @param outMax  输出上限
 * @param outMin  输出下限
 */
void PID_Inc_Init(PID_Inc *pid, float kp, float ki, float kd, float outMax, float outMin)
{
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->OutputMax = outMax;
    pid->OutputMin = outMin;
    PID_Inc_Reset(pid);
}

/**
 * PID_Inc_Reset — 重置增量式PID内部状态
 * 清零误差历史（e(k)/e(k-1)/e(k-2)）和累计输出
 * @param pid PID对象指针
 */
void PID_Inc_Reset(PID_Inc *pid)
{
    pid->Target = 0;
    pid->Error = 0;
    pid->LastError = 0;
    pid->PrevError = 0;
    pid->Result = 0;
}

/**
 * PID_Inc_SetTarget — 设置增量式PID的目标值
 * @param pid    PID对象指针
 * @param target 目标值
 */
void PID_Inc_SetTarget(PID_Inc *pid, float target)
{
    pid->Target = target;
}

/**
 * PID_Inc_Calc — 增量式PID核心计算
 *
 * 公式：
 *   Δu(k) = Kp·[e(k)-e(k-1)] + Ki·e(k) + Kd·[e(k)-2e(k-1)+e(k-2)]
 *   u(k)  = u(k-1) + Δu(k)
 *
 * 与位置式PID的区别：
 *   位置式输出绝对值，增量式输出变化量
 *   增量式天然抗积分饱和（限幅在输出端而非积分端）
 *   适合执行器本身带记忆的场景（电机、步进电机、舵机）
 *
 * 限幅策略：
 *   先计算完整结果再限幅，而非累加后限幅
 *   避免"超出部分被丢弃但下次仍从过大的值累加"的问题
 *
 * @param pid      PID对象指针
 * @param feedback 当前反馈值
 * @return float   本次累计输出 u(k)
 */
float PID_Inc_Calc(PID_Inc *pid, float feedback)
{
    /* === 滚动更新误差历史 === */
    pid->PrevError = pid->LastError;   // e(k-2) = e(k-1)
    pid->LastError = pid->Error;       // e(k-1) = e(k)
    pid->Error = pid->Target - feedback; // e(k)  = 新误差

    /* === 计算增量 Δu === */
    // P项：Kp · [e(k) - e(k-1)]        — 两次误差的差值
    // I项：Ki · e(k)                    — 当前误差（位置式积分项的差分形式）
    // D项：Kd · [e(k)-2e(k-1)+e(k-2)]  — 差分的差分（二阶差分）
    float delta = pid->Kp * (pid->Error - pid->LastError)
                + pid->Ki * pid->Error
                + pid->Kd * (pid->Error - 2.0f * pid->LastError + pid->PrevError);

    /* === 先算完整值再限幅，防止累积误差 === */
    float result = pid->Result + delta;

    if (result > pid->OutputMax)
        result = pid->OutputMax;
    else if (result < pid->OutputMin)
        result = pid->OutputMin;

    pid->Result = result;

    return pid->Result;
}
