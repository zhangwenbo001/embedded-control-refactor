/**
 * @file    task_q3.c
 * @brief   Q3 任务 - 陀螺仪转弯+循迹跨线（非阻塞版本）
 * 
 * 状态流程：
 *   Q3_GYRO_TURN_1 → Q3_STRAIGHT_1 → Q3_CROSS_DETECT_1
 *      → Q3_GYRO_TURN_2 → Q3_STRAIGHT_2 → Q3_CROSS_DETECT_2
 *      → Q3_FINISH
 * 
 * 关键设计：
 * - 使用陀螺仪精确控制转弯角度
 * - 跨线检测使用计数器，非阻塞方式
 * 
 * @date    2026-07-10
 */

#include "task_q3.h"  // 包含本任务头文件
#include "drivers.h"  // 包含硬件驱动声明

/* ==========================================
 * 静态变量
 * ========================================== */

/**
 * 目标角度
 * 
 * 用于 gyro_control() 和 angle_control()
 * 不同状态会设置不同的目标角度
 */
static float target_angle = 0;

/* ==========================================
 * 内部辅助函数
 * ========================================== */

/**
 * @brief 从编码器队列更新里程计
 * @param q3    Q3 任务状态机指针
 * 
 * 逻辑同 Q2 的 update_odometry_from_queue
 */
static void update_odometry_from_queue(TaskSM *q3)
{
    EncoderData enc;  // 临时存储编码器数据
    
    // 循环读取队列中的所有数据
    while (receive_encoder_data(&enc) == pdTRUE)
    {
        // 累加里程计
        q3->odometry += (enc.left_count + enc.right_count) / 2;
    }
}

/* ==========================================
 * 公共函数
 * ========================================== */

/**
 * @brief Q3 任务初始化
 * @param q3    Q3 任务状态机指针
 * 
 * 初始化步骤：
 * 1. 重置状态机
 * 2. 设置初始状态为 Q3_GYRO_TURN_1
 * 3. 初始化所有 PID 控制器
 * 4. 启动电机（初始前进）
 * 5. 启动超时计时
 */
void Q3_Init(TaskSM *q3)
{
    task_sm_init(q3);               // 重置状态机

    q3->state = Q3_GYRO_TURN_1;    // 初始状态：第一次转弯
    q3->odometry = 0;              // 里程计清零
    q3->step_count = 0;            // 跨线计数清零

    // 初始化所有 PID 控制器
    gyro_pid_init();                // 陀螺仪 PID
    tracing_pid_init();             // 循迹 PID
    angle_pid_init();               // 角度 PID

    remind_flag_set(1);             // 触发提示

    set_all_motor(1000, 1000);      // 启动电机，初始前进

    timeout_start(&q3->timeout, 15000);  // 15秒总超时
}

/**
 * @brief Q3 任务运行（非阻塞）
 * @param q3    Q3 任务状态机指针
 */
void Q3_Run(TaskSM *q3)
{
    // 如果任务未运行，直接返回
    if (!q3->is_running)
        return;

    // 从编码器队列更新里程计
    update_odometry_from_queue(q3);

    // 读取传感器数据（线程安全）
    float angle = get_sensor_angle();       // 当前角度
    int tracing = get_sensor_tracing();     // 循迹传感器值

    // 检查总超时
    if (timeout_is_expired(&q3->timeout))
    {
        stop_motor();
        q3->state = TASK_IDLE;
        q3->is_running = false;
        xEventGroupSetBits(xSystemEventGroup, EVT_TIMEOUT);
        return;
    }

    // 状态机
    switch (q3->state)
    {
    /* ===========================================
     * 状态1: 陀螺仪转到 -36 度
     * =========================================== */
    case Q3_GYRO_TURN_1:
        target_angle = -36;                 // 目标角度：-36度
        gyro_control(200, target_angle);    // 陀螺仪控制

        // 检查角度是否到位（±0.5度精度）
        if (angle >= -36.5 && angle <= -35.5)
        {
            gyro_pid_init();                // 重置陀螺仪 PID
            q3->step_count = 0;            // 跨线计数清零
            q3->odometry = 0;              // 里程计清零
            remind_flag_set(1);             // 触发提示
            q3->state = Q3_STRAIGHT_1;     // 切换到直行状态
            timeout_start(&q3->timeout, 5000);  // 5秒超时
        }
        break;

    /* ===========================================
     * 状态2: 直行过线
     * =========================================== */
    case Q3_STRAIGHT_1:
        angle_control(target_angle);        // 保持角度

        // 检查条件：里程 > 1780 且 检测到黑线
        if (q3->odometry > 1780 && tracing != 255)
        {
            angle_pid_init();               // 重置角度 PID
            q3->step_count = 0;            // 跨线计数清零
            remind_flag_set(1);
            q3->odometry = 0;
            q3->state = Q3_CROSS_DETECT_1; // 切换到跨线检测
            timeout_start(&q3->timeout, 5000);
        }
        break;

    /* ===========================================
     * 状态3: 跨线检测（走斑马线）
     * 
     * 非阻塞版：每次调用只检测一次
     * 用 step_count 记录跨过几条线
     * =========================================== */
    case Q3_CROSS_DETECT_1:
        position_control();                 // 位置控制

        // 非阻塞的跨线计数逻辑
        if (tracing == 255 && q3->step_count < 5)
        {
            q3->step_count++;               // 检测到白线，计数+1
        }
        else if (tracing != 255 && q3->step_count > 0)
        {
            q3->step_count--;               // 检测到黑线，计数-1
        }

        // 切换条件：跨线数 > 2 且 角度在指定范围
        if (q3->step_count > 2 &&
            ((angle > 90 && angle < 180) ||
             (angle > -180 && angle < -90)))
        {
            tracing_pid_init();
            stop_motor();
            q3->odometry = 0;
            remind_flag_set(1);
            q3->state = Q3_GYRO_TURN_2;    // 切换到第二次转弯
            timeout_start(&q3->timeout, 5000);
        }
        break;

    /* ===========================================
     * 状态4: 陀螺仪转到 -144 度
     * =========================================== */
    case Q3_GYRO_TURN_2:
        target_angle = -144;
        gyro_control(200, target_angle);

        if (angle >= -144.5 && angle <= -143.5)
        {
            gyro_pid_init();
            remind_flag_set(1);
            q3->odometry = 0;
            q3->state = Q3_STRAIGHT_2;
            timeout_start(&q3->timeout, 5000);
        }
        break;

    /* ===========================================
     * 状态5: 直行过线
     * =========================================== */
    case Q3_STRAIGHT_2:
        angle_control(target_angle);

        if (q3->odometry > 1780 && tracing != 255)
        {
            angle_pid_init();
            q3->step_count = 0;
            remind_flag_set(1);
            q3->odometry = 0;
            q3->state = Q3_CROSS_DETECT_2;
            timeout_start(&q3->timeout, 5000);
        }
        break;

    /* ===========================================
     * 状态6: 跨线检测
     * =========================================== */
    case Q3_CROSS_DETECT_2:
        position_control();

        if (tracing == 255 && q3->step_count < 5)
        {
            q3->step_count++;
        }
        else if (tracing != 255 && q3->step_count > 0)
        {
            q3->step_count--;
        }

        // 切换条件：跨线数 > 2 且 角度在 0-90 或 -90-0
        if (q3->step_count > 2 &&
            ((angle > 0 && angle < 90) ||
             (angle < 0 && angle > -90)))
        {
            stop_motor();
            tracing_pid_init();
            q3->odometry = 0;
            remind_flag_set(1);
            q3->state = Q3_FINISH;         // 任务完成
        }
        break;

    /* ===========================================
     * 状态7: 任务完成
     * =========================================== */
    case Q3_FINISH:
        stop_motor();
        q3->is_running = false;
        q3->state = TASK_IDLE;
        break;

    /* ===========================================
     * 错误状态
     * =========================================== */
    case TASK_ERROR:
        stop_motor();
        q3->is_running = false;
        break;

    default:
        break;
    }
}

/**
 * @brief Q3 FreeRTOS 任务入口函数
 * @param pvParameters  未使用
 * 
 * 执行流程：
 * 1. 初始化 Q3 状态机
 * 2. 进入无限循环
 * 3. 等待启动/停止事件（非阻塞）
 * 4. 如果在运行，执行状态机
 * 5. 精确等待 10ms
 */
void vQ3Task(void *pvParameters)
{
    const TickType_t xPeriod = pdMS_TO_TICKS(10);
    TickType_t xLastWakeTime = xTaskGetTickCount();

    Q3_Init(&mission.q3);  // 初始化 Q3 状态机

    for (;;)
    {
        // 等待事件（非阻塞）
        EventBits_t events = xEventGroupWaitBits(
            xSystemEventGroup,
            EVT_TASK_START_Q3 | EVT_TASK_STOP,
            pdTRUE, pdFALSE, 0
        );

        // 如果收到停止事件，停止电机
        if (events & EVT_TASK_STOP)
        {
            stop_motor();
        }

        // 如果任务正在运行，执行状态机
        if (mission.q3.is_running)
        {
            Q3_Run(&mission.q3);  // 非阻塞执行
        }

        // 精确等待 10ms
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
    }
}