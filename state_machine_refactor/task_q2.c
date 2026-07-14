/**
 * @file    task_q2.c
 * @brief   Q2 任务 - 多段循迹+直角转弯（非阻塞版本）
 * 
 * 状态流程：
 *   Q2_STRAIGHT → Q2_TURN_LEFT → Q2_TURN_RIGHT
 *      → Q2_STRAIGHT_AGAIN → Q2_FINISH
 * 
 * 关键设计：
 * - 每个状态只做一小步，条件满足才切状态
 * - 不使用 while 循环等待
 * - 使用队列获取编码器数据
 * - 使用互斥量安全读取传感器
 * 
 * @date    2026-07-10
 */

#include "task_q2.h"  // 包含本任务头文件
#include "drivers.h"  // 包含硬件驱动声明

/* ==========================================
 * 静态变量
 * ========================================== */

/**
 * 目标角度
 * 
 * 用于 angle_control() 保持小车方向
 * 不同状态会设置不同的目标角度
 */
static float target_angle = 0;

/* ==========================================
 * 内部辅助函数
 * ========================================== */

/**
 * @brief 从编码器队列更新里程计
 * @param q2    Q2 任务状态机指针
 * 
 * 从队列读取所有编码器数据，累加到里程计
 * 
 * 里程计用途：
 * - 判断直行距离是否达标
 * - 判断转弯是否完成
 * 
 * 注意：每次调用只读当前队列中的数据，不阻塞
 */
static void update_odometry_from_queue(TaskSM *q2)
{
    EncoderData enc;  // 临时存储编码器数据
    
    // 循环读取队列中的所有数据
    while (receive_encoder_data(&enc) == pdTRUE)
    {
        // 左右轮平均值作为里程计增量
        q2->odometry += (enc.left_count + enc.right_count) / 2;
    }
}

/* ==========================================
 * 公共函数
 * ========================================== */

/**
 * @brief Q2 任务初始化
 * @param q2    Q2 任务状态机指针
 * 
 * 初始化步骤：
 * 1. 重置状态机（清零所有字段）
 * 2. 设置初始状态
 * 3. 初始化 PID 控制器
 * 4. 设置目标角度
 * 5. 启动超时计时
 */
void Q2_Init(TaskSM *q2)
{
    task_sm_init(q2);           // 重置状态机

    q2->state = Q2_STRAIGHT;   // 初始状态：直行
    q2->odometry = 0;          // 里程计清零
    q2->step_count = 0;        // 跨线计数清零

    // 初始化 PID 控制器
    angle_pid_init();           // 角度 PID
    tracing_pid_init();         // 循迹 PID
    
    target_angle = 0;           // 初始目标角度：0度（正前方）

    remind_flag_set(1);         // 触发提示（表示任务开始）

    timeout_start(&q2->timeout, 10000);  // 10秒总超时
}

/**
 * @brief Q2 任务运行（非阻塞）
 * @param q2    Q2 任务状态机指针
 * 
 * 每次调用流程：
 * 1. 检查是否在运行
 * 2. 从队列更新里程计
 * 3. 读取传感器数据（线程安全）
 * 4. 检查总超时
 * 5. 执行当前状态逻辑
 * 6. 立即返回（不等待）
 */
void Q2_Run(TaskSM *q2)
{
    // 如果任务未运行，直接返回
    if (!q2->is_running)
        return;

    // 从编码器队列更新里程计
    update_odometry_from_queue(q2);

    // 读取传感器数据（线程安全，通过互斥量保护）
    float angle = get_sensor_angle();       // 获取当前角度
    int tracing = get_sensor_tracing();     // 获取循迹传感器值

    // 检查总超时（防止任务永久运行）
    if (timeout_is_expired(&q2->timeout))
    {
        stop_motor();                       // 停止电机
        q2->state = TASK_IDLE;              // 切换到空闲状态
        q2->is_running = false;             // 标记任务停止
        xEventGroupSetBits(xSystemEventGroup, EVT_TIMEOUT);  // 通知超时
        return;                             // 返回
    }

    // 状态机：根据当前状态执行对应逻辑
    switch (q2->state)
    {
    /* ===========================================
     * 状态1: 直行 - 等待检测到黑线且里程达标
     * =========================================== */
    case Q2_STRAIGHT:
        // 执行角度控制，保持正前方
        angle_control(target_angle);

        // 检查切换条件：检测到黑线 且 里程 > 1000
        if (tracing != 255 && q2->odometry > 1000)
        {
            remind_flag_set(1);             // 触发提示
            q2->odometry = 0;              // 清零里程计
            angle_pid_init();               // 重置角度 PID
            q2->state = Q2_TURN_LEFT;      // 切换到左转状态
            timeout_start(&q2->timeout, 5000);  // 5秒超时
        }
        break;  // ← 关键：无论是否切状态，都立即退出！

    /* ===========================================
     * 状态2: 左转 - 等待角度到位
     * =========================================== */
    case Q2_TURN_LEFT:
        // 执行位置控制（循迹+角度）
        position_control();

        // 检查切换条件：角度 < -162 且 检测到白线
        if (angle < -162 && tracing == 255)
        {
            tracing_pid_init();             // 重置循迹 PID
            remind_flag_set(1);             // 触发提示
            q2->odometry = 0;              // 清零里程计
            q2->state = Q2_TURN_RIGHT;     // 切换到右转状态
            timeout_start(&q2->timeout, 5000);  // 5秒超时
        }
        break;

    /* ===========================================
     * 状态3: 右转 - 等待里程和循迹
     * =========================================== */
    case Q2_TURN_RIGHT:
        target_angle = 179.5;               // 目标角度：179.5度（右转）
        angle_control(target_angle);        // 执行角度控制

        // 检查切换条件：里程 > 1000 且 检测到黑线
        if (q2->odometry > 1000 && tracing != 255)
        {
            angle_pid_init();               // 重置角度 PID
            remind_flag_set(1);             // 触发提示
            q2->odometry = 0;              // 清零里程计
            q2->state = Q2_STRAIGHT_AGAIN; // 切换到直行状态
            timeout_start(&q2->timeout, 5000);  // 5秒超时
        }
        break;

    /* ===========================================
     * 状态4: 转弯后直行 - 等待角度和循迹
     * =========================================== */
    case Q2_STRAIGHT_AGAIN:
        // 执行位置控制
        position_control();

        // 检查切换条件：角度在 0-20 之间 且 检测到白线
        if ((angle < 20 && angle > 0) && tracing == 255)
        {
            tracing_pid_init();             // 重置循迹 PID
            stop_motor();                   // 停止电机
            remind_flag_set(1);             // 触发提示
            q2->state = Q2_FINISH;          // 切换到完成状态
        }
        break;

    /* ===========================================
     * 状态5: 任务完成
     * =========================================== */
    case Q2_FINISH:
        stop_motor();                       // 停止电机
        q2->is_running = false;             // 标记任务停止
        q2->state = TASK_IDLE;              // 切换到空闲状态
        break;

    /* ===========================================
     * 错误状态
     * =========================================== */
    case TASK_ERROR:
        stop_motor();                       // 停止电机
        q2->is_running = false;             // 标记任务停止
        break;

    default:
        break;
    }
}

/**
 * @brief Q2 FreeRTOS 任务入口函数
 * @param pvParameters  未使用
 * 
 * 任务特性：
 * - 周期：10ms（使用 vTaskDelayUntil 保证精确）
 * - 模式：非阻塞
 * 
 * 执行流程：
 * 1. 初始化 Q2 状态机
 * 2. 进入无限循环
 * 3. 等待启动/停止事件（非阻塞）
 * 4. 如果在运行，执行状态机
 * 5. 精确等待 10ms
 */
void vQ2Task(void *pvParameters)
{
    const TickType_t xPeriod = pdMS_TO_TICKS(10);  // 10ms 周期
    TickType_t xLastWakeTime = xTaskGetTickCount(); // 记录上次唤醒时间

    Q2_Init(&mission.q2);  // 初始化 Q2 状态机

    for (;;)
    {
        // 等待事件（非阻塞，超时=0）
        EventBits_t events = xEventGroupWaitBits(
            xSystemEventGroup,          // 事件组句柄
            EVT_TASK_START_Q2 | EVT_TASK_STOP,  // 等待的事件位
            pdTRUE,                     // 退出时清除事件位
            pdFALSE,                    // 任意位即可（OR 逻辑）
            0                           // 非阻塞
        );

        // 如果收到停止事件，停止电机
        if (events & EVT_TASK_STOP)
        {
            stop_motor();
        }

        // 如果任务正在运行，执行状态机
        if (mission.q2.is_running)
        {
            Q2_Run(&mission.q2);  // 非阻塞执行
        }

        // 精确等待 10ms（补偿执行时间）
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
    }
}