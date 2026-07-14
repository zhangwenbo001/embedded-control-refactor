/**
 * @file    task_q4.c
 * @brief   Q4 任务 - 多圈循迹（非阻塞版本）
 * 
 * 状态流程：
 *   Q4_GYRO_TURN_1 → Q4_STRAIGHT_1 → Q4_CROSS_DETECT_1
 *      → Q4_GYRO_TURN_2 → Q4_STRAIGHT_2 → Q4_CROSS_DETECT_2
 *      → Q4_CIRCLE_CHECK → (循环或完成)
 * 
 * 与 Q3 的区别：
 * 1. 使用独立的状态值（Q4_xxx = 30-39）
 * 2. 有圈数检查，跑 4 圈后停止
 * 
 * @date    2026-07-10
 */

#include "task_q4.h"  // 包含本任务头文件
#include "drivers.h"  // 包含硬件驱动声明

/* ==========================================
 * 宏定义
 * ========================================== */

#define MAX_CIRCLE_NUM 4  // 最大圈数，跑 4 圈后停止

/* ==========================================
 * 静态变量
 * ========================================== */

/**
 * 目标角度
 * 
 * 用于 gyro_control() 和 angle_control()
 */
static float target_angle = 0;

/* ==========================================
 * 内部辅助函数
 * ========================================== */

/**
 * @brief 从编码器队列更新里程计
 * @param q4    Q4 任务状态机指针
 */
static void update_odometry_from_queue(TaskSM *q4)
{
    EncoderData enc;
    
    while (receive_encoder_data(&enc) == pdTRUE)
    {
        q4->odometry += (enc.left_count + enc.right_count) / 2;
    }
}

/* ==========================================
 * 公共函数
 * ========================================== */

/**
 * @brief Q4 任务初始化
 * @param q4    Q4 任务状态机指针
 * 
 * 初始化步骤：
 * 1. 重置状态机
 * 2. 设置初始状态为 Q4_GYRO_TURN_1
 * 3. 圈数清零
 * 4. 初始化 PID 控制器
 * 5. 启动电机
 * 6. 启动超时计时
 */
void Q4_Init(TaskSM *q4)
{
    task_sm_init(q4);               // 重置状态机

    q4->state = Q4_GYRO_TURN_1;    // 初始状态：第一次转弯
    q4->odometry = 0;              // 里程计清零
    q4->step_count = 0;            // 跨线计数清零
    q4->circle_num = 0;            // 圈数清零

    // 初始化 PID 控制器
    gyro_pid_init();
    tracing_pid_init();
    angle_pid_init();

    remind_flag_set(1);
    set_all_motor(1000, 1000);      // 启动电机

    timeout_start(&q4->timeout, 30000);  // 30秒总超时
}

/**
 * @brief Q4 任务运行（非阻塞）
 * @param q4    Q4 任务状态机指针
 */
void Q4_Run(TaskSM *q4)
{
    if (!q4->is_running)
        return;

    update_odometry_from_queue(q4);

    float angle = get_sensor_angle();
    int tracing = get_sensor_tracing();

    if (timeout_is_expired(&q4->timeout))
    {
        stop_motor();
        q4->state = TASK_IDLE;
        q4->is_running = false;
        xEventGroupSetBits(xSystemEventGroup, EVT_TIMEOUT);
        return;
    }

    switch (q4->state)
    {
    /* ===========================================
     * 状态1: 陀螺仪转到 -36 度
     * =========================================== */
    case Q4_GYRO_TURN_1:
        target_angle = -36;
        gyro_control(200, target_angle);

        if (angle >= -36.5 && angle <= -35.5)
        {
            gyro_pid_init();
            q4->step_count = 0;
            q4->odometry = 0;
            remind_flag_set(1);
            q4->state = Q4_STRAIGHT_1;
            timeout_start(&q4->timeout, 5000);
        }
        break;

    /* ===========================================
     * 状态2: 直行过线
     * =========================================== */
    case Q4_STRAIGHT_1:
        angle_control(target_angle);

        if (q4->odometry > 1780 && tracing != 255)
        {
            angle_pid_init();
            q4->step_count = 0;
            remind_flag_set(1);
            q4->odometry = 0;
            q4->state = Q4_CROSS_DETECT_1;
            timeout_start(&q4->timeout, 5000);
        }
        break;

    /* ===========================================
     * 状态3: 跨线检测
     * =========================================== */
    case Q4_CROSS_DETECT_1:
        position_control();

        if (tracing == 255 && q4->step_count < 5)
        {
            q4->step_count++;
        }
        else if (tracing != 255 && q4->step_count > 0)
        {
            q4->step_count--;
        }

        if (q4->step_count > 2 &&
            ((angle > 90 && angle < 180) ||
             (angle > -180 && angle < -90)))
        {
            tracing_pid_init();
            stop_motor();
            q4->odometry = 0;
            remind_flag_set(1);
            q4->state = Q4_GYRO_TURN_2;
            timeout_start(&q4->timeout, 5000);
        }
        break;

    /* ===========================================
     * 状态4: 陀螺仪转到 -144 度
     * =========================================== */
    case Q4_GYRO_TURN_2:
        target_angle = -144;
        gyro_control(200, target_angle);

        if (angle >= -144.5 && angle <= -143.5)
        {
            gyro_pid_init();
            remind_flag_set(1);
            q4->odometry = 0;
            q4->state = Q4_STRAIGHT_2;
            timeout_start(&q4->timeout, 5000);
        }
        break;

    /* ===========================================
     * 状态5: 直行过线
     * =========================================== */
    case Q4_STRAIGHT_2:
        angle_control(target_angle);

        if (q4->odometry > 1780 && tracing != 255)
        {
            angle_pid_init();
            q4->step_count = 0;
            remind_flag_set(1);
            q4->odometry = 0;
            q4->state = Q4_CROSS_DETECT_2;
            timeout_start(&q4->timeout, 5000);
        }
        break;

    /* ===========================================
     * 状态6: 跨线检测
     * =========================================== */
    case Q4_CROSS_DETECT_2:
        position_control();

        if (tracing == 255 && q4->step_count < 5)
        {
            q4->step_count++;
        }
        else if (tracing != 255 && q4->step_count > 0)
        {
            q4->step_count--;
        }

        if (q4->step_count > 2 &&
            ((angle > 0 && angle < 90) ||
             (angle < 0 && angle > -90)))
        {
            stop_motor();
            tracing_pid_init();
            q4->odometry = 0;
            remind_flag_set(1);
            q4->state = Q4_CIRCLE_CHECK;    // 切换到圈数检查
        }
        break;

    /* ===========================================
     * 状态7: 圈数检查
     * =========================================== */
    case Q4_CIRCLE_CHECK:
        q4->circle_num++;                   // 圈数 +1

        if (q4->circle_num >= MAX_CIRCLE_NUM)
        {
            // 跑完 4 圈，任务完成
            q4->state = Q4_FINISH;
        }
        else
        {
            // 还没跑完，继续下一圈
            q4->odometry = 0;
            q4->state = Q4_GYRO_TURN_1;    // 回到第一次转弯
            timeout_start(&q4->timeout, 10000);  // 重置超时
        }
        break;

    /* ===========================================
     * 状态8: 任务完成
     * =========================================== */
    case Q4_FINISH:
        stop_motor();
        q4->is_running = false;
        q4->state = TASK_IDLE;
        break;

    case TASK_ERROR:
        stop_motor();
        q4->is_running = false;
        break;

    default:
        break;
    }
}

/**
 * @brief Q4 FreeRTOS 任务入口函数
 * @param pvParameters  未使用
 */
void vQ4Task(void *pvParameters)
{
    const TickType_t xPeriod = pdMS_TO_TICKS(10);
    TickType_t xLastWakeTime = xTaskGetTickCount();

    Q4_Init(&mission.q4);  // 初始化 Q4 状态机

    for (;;)
    {
        EventBits_t events = xEventGroupWaitBits(
            xSystemEventGroup,
            EVT_TASK_START_Q4 | EVT_TASK_STOP,
            pdTRUE, pdFALSE, 0
        );

        if (events & EVT_TASK_STOP)
        {
            stop_motor();
        }

        if (mission.q4.is_running)
        {
            Q4_Run(&mission.q4);
        }

        vTaskDelayUntil(&xLastWakeTime, xPeriod);
    }
}