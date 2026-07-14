#ifndef PID_H
#define PID_H

typedef struct {
    float Kp, Ki, Kd;            // PID三系数
    float IntegralLimit;          // 积分项限幅（抗积分饱和）
    float OutputMax, OutputMin;   // 输出限幅

    float Target;                 // 目标值
    float Error, LastError;       // 当前误差 e(k)、上次误差 e(k-1)
    float Pout, Iout, Dout;      // P/I/D 三项分量
    float Output;                 // 总输出 u(k)
    int IntegralValid;            // 积分是否已初始化（首次调用时不积分）
} PID;

void PID_Init(PID *pid, float kp, float ki, float kd, float iLimit, float outMax, float outMin);
void PID_Reset(PID *pid);
void PID_SetTarget(PID *pid, float target);
float PID_Calc(PID *pid, float feedback);
float PID_Calc_Angle(PID *pid, float feedback);

#endif
