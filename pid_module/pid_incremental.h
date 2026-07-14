#ifndef PID_INCREMENTAL_H
#define PID_INCREMENTAL_H

typedef struct {
    float Kp, Ki, Kd;               // PID三系数
    float OutputMax, OutputMin;     // 输出限幅

    float Target;                   // 目标值
    float Error, LastError, PrevError;  // e(k), e(k-1), e(k-2)
    float Result;                   // 累计输出 u(k)
} PID_Inc;

void PID_Inc_Init(PID_Inc *pid, float kp, float ki, float kd, float outMax, float outMin);
void PID_Inc_Reset(PID_Inc *pid);
void PID_Inc_SetTarget(PID_Inc *pid, float target);
float PID_Inc_Calc(PID_Inc *pid, float feedback);

#endif
