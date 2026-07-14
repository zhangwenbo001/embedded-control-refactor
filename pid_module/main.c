#include <stdio.h>
#include "pid.h"
#include "pid_incremental.h"

/**
 * demo_position_pid — 演示位置式PID的响应过程
 * 模拟一个系统从0逐步逼近目标值100的过程
 */
static void demo_position_pid(void)
{
    PID pid;
    PID_Init(&pid, 10, 0.5, 2, 500, 1000, -1000);

    float target = 100;
    float feedback = 0;

    PID_SetTarget(&pid, target);

    printf("Step | Target | Feedback |  Pout  |  Iout  |  Dout  | Output\n");
    printf("-----|--------|----------|--------|--------|--------|--------\n");

    for (int i = 0; i < 20; i++)
    {
        float out = PID_Calc(&pid, feedback);

        printf("%4d | %6.1f | %8.1f | %6.2f | %6.2f | %6.2f | %6.2f\n",
               i, target, feedback, pid.Pout, pid.Iout, pid.Dout, out);

        feedback += out * 0.01f;   // 模拟系统响应：输出乘以系数后累加到反馈
    }
}

/**
 * demo_incremental_pid — 演示增量式PID的响应过程
 * 模拟速度控制场景，输出变化量累加驱动系统
 */
static void demo_incremental_pid(void)
{
    PID_Inc pid;
    PID_Inc_Init(&pid, 8, 0.3, 1, 500, -500);

    float target = 100;
    float feedback = 0;

    PID_Inc_SetTarget(&pid, target);

    printf("Step | Target | Feedback | Delta   | Output\n");
    printf("-----|--------|----------|---------|--------\n");

    for (int i = 0; i < 20; i++)
    {
        float out = PID_Inc_Calc(&pid, feedback);

        printf("%4d | %6.1f | %8.1f | %7.2f | %6.2f\n",
               i, target, feedback, pid.Result - (i > 0 ? 0 : 0), out);

        feedback += out * 0.01f;
    }
}

/**
 * demo_angle_pid — 演示角度PID的环绕处理
 * 目标10°，当前350°，验证角度环绕修正的效果
 */
static void demo_angle_pid(void)
{
    PID pid;
    PID_Init(&pid, 5, 0, 3, 100, 500, -500);

    float target = 10;
    float feedback = 350;

    PID_SetTarget(&pid, target);
    float out = PID_Calc_Angle(&pid, feedback);

    printf("=== 角度环绕修正演示 ===\n");
    printf("目标角度 : %.1f°\n", target);
    printf("当前角度 : %.1f°\n", feedback);
    printf("修正后误差: %.1f°\n", pid.Error);
    printf("PID输出   : %.2f\n", out);
    printf("说明: 未修正时误差=-350° (反向转350°)\n");
    printf("      修正后误差=10°  (正向转10°，方向正确)\n");
}

/**
 * demo_target_zero — 演示 Target=0 时积分功能正常
 * 目标速度为0的PID调速场景
 */
static void demo_target_zero(void)
{
    PID pid;
    PID_Init(&pid, 5, 1, 0.5, 200, 500, -500);

    float target = 0;
    float feedback = 50;

    PID_SetTarget(&pid, target);

    printf("\n=== Target=0 积分功能演示 ===\n");
    printf("Step | Target | Feedback |  Iout\n");
    printf("-----|--------|----------|--------\n");

    for (int i = 0; i < 24; i++)
    {
        float out = PID_Calc(&pid, feedback);
        printf("%4d | %6.1f | %8.1f | %6.2f\n", i, target, feedback, pid.Iout);
        feedback -= out * 0.02f;
    }
}

int main()
{
    printf("========================================\n");
    printf("    PID Control Module — Demo Program   \n");
    printf("========================================\n\n");

    demo_position_pid();
    printf("\n----------------------------------------\n\n");

    demo_incremental_pid();
    printf("\n----------------------------------------\n\n");

    demo_angle_pid();
    printf("\n----------------------------------------\n\n");

    demo_target_zero();

    return 0;
}
