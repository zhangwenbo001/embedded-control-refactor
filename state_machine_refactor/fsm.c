/**
 * @file    fsm.c
 * @brief   非阻塞状态机框架 - 实现文件
 * 
 * 实现内容：
 * 1. 系统时间管理
 * 2. 超时监视器
 * 3. 任务状态机初始化
 * 4. 任务启动/停止控制
 * 5. 传感器数据访问（线程安全）
 * 6. 队列操作
 * 
 * @date    2026-07-10
 */

#include "fsm.h"      // 包含本模块头文件
#include <string.h>   // 用于 memset、memcpy

/* ==========================================
 * 全局变量定义
 * ========================================== */

/**
 * 系统毫秒计数器
 * 
 * - 在 SysTick 中断中调用 system_ms_inc() 自增
 * - 每 1ms 递增一次
 * - 使用 volatile 关键字，防止编译器优化
 */
static volatile uint32_t system_ms = 0;

/**
 * 全局事件组
 * 
 * 所有任务共享同一个事件组
 * 用于发送启动/停止/超时等控制事件
 */
EventGroupHandle_t xSystemEventGroup = NULL;

/**
 * 编码器队列
 * 
 * - 编码器中断（ISR）写入数据
 * - Q2/Q3/Q4 任务读取数据
 * - 深度 32，足够缓冲高频中断
 */
QueueHandle_t xEncoderQueue = NULL;

/**
 * 命令队列
 * 
 * - UI 任务写入命令
 * - Cmd_Task 读取并执行
 * - 深度 16，足够缓冲用户操作
 */
QueueHandle_t xCommandQueue = NULL;

/**
 * 传感器互斥量
 * 
 * 保护 shared_sensor 数据
 * 同一时刻只有一个任务能读写传感器数据
 */
SemaphoreHandle_t xSensorMutex = NULL;

/**
 * 共享传感器数据
 * 
 * 存储当前的传感器状态：
 * - angle：陀螺仪角度
 * - tracing_data：循迹传感器值
 * - left_encoder/right_encoder：编码器累计值
 * 
 * 访问时必须先获取 xSensorMutex 互斥量
 */
SensorData shared_sensor = {0};

/**
 * 全局任务管理器
 * 
 * 包含 Q1-Q4 所有任务的状态机实例
 * 通过 mission.q2、mission.q3 等访问
 */
MissionManager mission;

/* ==========================================
 * 系统时间函数
 * ========================================== */

/**
 * @brief 获取系统毫秒数
 * 
 * 读取全局计时器 system_ms
 * 
 * 注意：
 * - 在 SysTick 中断中调用 system_ms_inc() 自增
 * - Cortex-M0+ 是 32 位，直接读 uint32_t 是原子的
 * - 如果是更复杂的 MCU，可能需要关中断读取
 */
uint32_t get_system_ms(void)
{
    return system_ms;  // 直接返回当前毫秒数
}

/**
 * @brief 系统时间自增
 * 
 * 在 SysTick_Handler 中调用，每 1ms 调用一次
 * 
 * 使用方法：
 * void SysTick_Handler(void)
 * {
 *     system_ms_inc();  // 自增毫秒计数
 *     // ... 其他处理
 * }
 */
void system_ms_inc(void)
{
    system_ms++;  // 毫秒计数器加 1
}

/* ==========================================
 * 超时监视器函数
 * ========================================== */

/**
 * @brief 启动超时计时
 * @param tw    超时监视器指针
 * @param ms    超时时限（毫秒）
 * 
 * 用法示例：
 * timeout_start(&q2->timeout, 5000);  // 5秒超时
 * // ... 等待条件满足
 * if (timeout_is_expired(&q2->timeout)) {
 *     // 超时处理
 * }
 */
void timeout_start(TimeoutWatch *tw, uint32_t ms)
{
    tw->start_time = get_system_ms();  // 记录开始时刻
    tw->timeout_ms = ms;               // 设置超时时限
    tw->enabled = true;                // 启用超时功能
}

/**
 * @brief 检查是否超时
 * @param tw    超时监视器指针
 * @return      true=已超时, false=未超时
 * 
 * 逻辑：
 * 1. 如果未启用，返回 false
 * 2. 计算已过去的时间
 * 3. 如果超过时限，禁用并返回 true
 * 4. 否则返回 false
 */
bool timeout_is_expired(TimeoutWatch *tw)
{
    // 如果超时功能未启用，直接返回 false
    if (!tw->enabled)
        return false;

    // 计算已过去的时间（处理 uint32_t 溢出）
    if ((get_system_ms() - tw->start_time) >= tw->timeout_ms)
    {
        tw->enabled = false;  // 超时后自动禁用
        return true;          // 返回已超时
    }
    return false;  // 未超时
}

/**
 * @brief 停止超时计时
 * @param tw    超时监视器指针
 * 
 * 手动禁用超时功能
 */
void timeout_stop(TimeoutWatch *tw)
{
    tw->enabled = false;  // 禁用超时
}

/* ==========================================
 * 任务状态机函数
 * ========================================== */

/**
 * @brief 初始化单个任务状态机
 * @param sm    任务状态机指针
 * 
 * 操作：
 * 1. 用 memset 清零整个结构体
 * 2. 设置初始状态为 TASK_IDLE
 * 3. 设置 is_running 为 false
 */
void task_sm_init(TaskSM *sm)
{
    memset(sm, 0, sizeof(TaskSM));  // 清零所有字段
    sm->state = TASK_IDLE;          // 初始状态：空闲
    sm->is_running = false;         // 初始不运行
}

/**
 * @brief 初始化整个任务管理器和通信对象
 * 
 * 会在 main() 中调用，必须在创建任务之前
 * 
 * 创建顺序：
 * 1. 初始化任务状态机
 * 2. 创建事件组
 * 3. 创建编码器队列
 * 4. 创建命令队列
 * 5. 创建传感器互斥量
 */
void mission_init(void)
{
    // 初始化四个任务状态机
    task_sm_init(&mission.q1);  // Q1 简单任务
    task_sm_init(&mission.q2);  // Q2 循迹转弯
    task_sm_init(&mission.q3);  // Q3 陀螺仪跨线
    task_sm_init(&mission.q4);  // Q4 多圈循迹
    
    mission.current_task = 0;   // 当前无任务运行

    // 创建事件组（如果还没创建）
    if (xSystemEventGroup == NULL)
    {
        xSystemEventGroup = xEventGroupCreate();
    }

    // 创建编码器队列（深度 32，每个元素是 EncoderData）
    if (xEncoderQueue == NULL)
    {
        xEncoderQueue = xQueueCreate(ENCODER_QUEUE_LENGTH, sizeof(EncoderData));
    }

    // 创建命令队列（深度 16，每个元素是 Command）
    if (xCommandQueue == NULL)
    {
        xCommandQueue = xQueueCreate(CMD_QUEUE_LENGTH, sizeof(Command));
    }

    // 创建传感器互斥量
    if (xSensorMutex == NULL)
    {
        xSensorMutex = xSemaphoreCreateMutex();
    }

    // 清空共享传感器数据
    memset(&shared_sensor, 0, sizeof(SensorData));
}

/**
 * @brief 启动指定任务
 * @param task_num  任务编号 (1-4)
 * 
 * 流程：
 * 1. 先停止所有当前任务
 * 2. 设置目标任务的 is_running = true
 * 3. 设置初始状态
 * 4. 启动超时计时
 * 5. 通过事件组通知任务开始
 * 
 * 注意：is_running 只能由 Cmd_Task 修改
 */
void mission_start_task(uint8_t task_num)
{
    // 先停止当前任务
    mission_stop_all();

    // 设置当前任务编号
    mission.current_task = task_num;

    // 根据任务号启动对应任务
    switch (task_num)
    {
    case 1:
        // Q1 是简单任务，无复杂状态机
        mission.q1.is_running = true;
        mission.q1.state = TASK_IDLE;
        break;
        
    case 2:
        // Q2：多段循迹+直角转弯
        mission.q2.is_running = true;           // 标记任务运行
        mission.q2.state = Q2_STRAIGHT;         // 初始状态：直行
        timeout_start(&mission.q2.timeout, 10000);  // 10秒总超时
        xEventGroupSetBits(xSystemEventGroup, EVT_TASK_START_Q2);  // 通知 Q2 任务
        break;
        
    case 3:
        // Q3：陀螺仪转弯+循迹跨线
        mission.q3.is_running = true;           // 标记任务运行
        mission.q3.state = Q3_GYRO_TURN_1;      // 初始状态：第一次转弯
        timeout_start(&mission.q3.timeout, 15000);  // 15秒总超时
        xEventGroupSetBits(xSystemEventGroup, EVT_TASK_START_Q3);  // 通知 Q3 任务
        break;
        
    case 4:
        // Q4：多圈循迹
        mission.q4.is_running = true;           // 标记任务运行
        mission.q4.state = Q4_GYRO_TURN_1;      // 初始状态：第一次转弯
        mission.q4.circle_num = 0;              // 圈数从 0 开始
        timeout_start(&mission.q4.timeout, 30000);  // 30秒总超时
        xEventGroupSetBits(xSystemEventGroup, EVT_TASK_START_Q4);  // 通知 Q4 任务
        break;
        
    default:
        // 无效的任务编号，不处理
        break;
    }
}

/**
 * @brief 停止所有任务
 * 
 * 操作：
 * 1. 设置 current_task = 0
 * 2. 重置所有任务状态机（is_running 会被设为 false）
 * 3. 发送 EVT_TASK_STOP 事件
 */
void mission_stop_all(void)
{
    mission.current_task = 0;  // 清除当前任务

    // 重置所有状态机（task_sm_init 会将 is_running 设为 false）
    task_sm_init(&mission.q1);
    task_sm_init(&mission.q2);
    task_sm_init(&mission.q3);
    task_sm_init(&mission.q4);

    // 发送停止事件，通知所有任务
    xEventGroupSetBits(xSystemEventGroup, EVT_TASK_STOP);
}

/* ==========================================
 * 传感器数据访问函数（线程安全）
 * ========================================== */

/**
 * @brief 获取当前角度（线程安全）
 * @return      当前角度值
 * 
 * 通过互斥量保护，确保多任务安全读取
 * 
 * 用法：
 * float angle = get_sensor_angle();
 * if (angle > 90) { ... }
 */
float get_sensor_angle(void)
{
    float angle = 0;  // 默认返回 0
    
    // 尝试获取互斥量（最多等待 10ms）
    if (xSemaphoreTake(xSensorMutex, pdMS_TO_TICKS(10)) == pdTRUE)
    {
        angle = shared_sensor.angle;  // 临界区：读取角度
        xSemaphoreGive(xSensorMutex);  // 释放互斥量
    }
    
    return angle;  // 返回角度值（获取失败时返回 0）
}

/**
 * @brief 获取循迹传感器数据（线程安全）
 * @return      循迹传感器值（255=白线，其他=黑线）
 * 
 * 逻辑同 get_sensor_angle
 */
int get_sensor_tracing(void)
{
    int tracing = 255;  // 默认返回白线（安全值）
    
    if (xSemaphoreTake(xSensorMutex, pdMS_TO_TICKS(10)) == pdTRUE)
    {
        tracing = shared_sensor.tracing_data;  // 读取循迹数据
        xSemaphoreGive(xSensorMutex);          // 释放互斥量
    }
    
    return tracing;
}

/**
 * @brief 更新传感器数据（线程安全）
 * @param data  新的传感器数据
 * 
 * 通常在专门的采集任务中调用
 * 或者在编码器/陀螺仪中断的下半部调用
 */
void update_sensor_data(SensorData *data)
{
    if (xSemaphoreTake(xSensorMutex, pdMS_TO_TICKS(10)) == pdTRUE)
    {
        memcpy(&shared_sensor, data, sizeof(SensorData));  // 拷贝数据
        xSemaphoreGive(xSensorMutex);  // 释放互斥量
    }
}

/* ==========================================
 * 队列操作函数
 * ========================================== */

/**
 * @brief 从编码器队列读取数据
 * @param data  输出参数，存储读取到的数据
 * @return      pdTRUE=成功, pdFALSE=队列为空
 * 
 * 非阻塞读取，每次只读一条
 * Q2/Q3/Q4 任务调用，更新里程计
 */
BaseType_t receive_encoder_data(EncoderData *data)
{
    // 检查队列是否有效
    if (xEncoderQueue == NULL)
        return pdFALSE;

    // 非阻塞读取（超时=0）
    return xQueueReceive(xEncoderQueue, data, 0);
}

/**
 * @brief 从命令队列读取命令
 * @param cmd   输出参数，存储读取到的命令
 * @return      pdTRUE=成功, pdFALSE=队列为空
 * 
 * Cmd_Task 调用，执行 UI 发来的命令
 */
BaseType_t receive_command(Command *cmd)
{
    if (xCommandQueue == NULL)
        return pdFALSE;

    return xQueueReceive(xCommandQueue, cmd, 0);  // 非阻塞
}

/**
 * @brief 发送命令到命令队列
 * @param type  命令类型
 * @param param 命令参数
 * 
 * UI 任务调用，发送控制命令
 * 
 * 用法示例：
 * send_command(CMD_START_TASK, 2);  // 启动 Q2 任务
 * send_command(CMD_STOP_ALL, 0);    // 停止所有任务
 */
void send_command(CommandType type, int32_t param)
{
    Command cmd;        // 临时命令变量
    cmd.type = type;    // 设置命令类型
    cmd.param = param;  // 设置命令参数

    // 发送到队列（最多等待 10ms）
    if (xCommandQueue != NULL)
    {
        xQueueSend(xCommandQueue, &cmd, pdMS_TO_TICKS(10));
    }
}