/**
 * @file    main_freertos.c
 * @brief   FreeRTOS 主函数示例
 * 
 * 本文件展示：
 * 1. 如何初始化系统
 * 2. 如何创建 FreeRTOS 任务
 * 3. 如何启动调度器
 * 4. SysTick 中断处理
 * 5. 命令处理任务实现
 * 
 * 任务架构：
 * ┌─────────────┐
 * │  UI_Task    │  优先级 1（最低）
 * │  20ms 周期  │
 * └──────┬──────┘
 *        │ 队列
 *        ▼
 * ┌─────────────┐
 * │  Cmd_Task   │  优先级 2（中等）
 * │  阻塞等待   │
 * └──────┬──────┘
 *        │ 事件组
 *        ▼
 * ┌──────────────────────────────────┐
 * │  Q2/Q3/Q4_Task  优先级 2（中等） │
 * │  10ms 周期                       │
 * └──────────────────────────────────┘
 * 
 * @date    2026-07-10
 */

/* ==========================================
 * 头文件包含
 * ========================================== */
#include "FreeRTOS.h"   // FreeRTOS 核心
#include "task.h"       // 任务管理
#include "fsm.h"        // 状态机框架
#include "task_q2.h"    // Q2 任务
#include "task_q3.h"    // Q3 任务
#include "task_q4.h"    // Q4 任务
#include "task_ui.h"    // UI 任务

/* ==========================================
 * 任务优先级定义
 * 
 * 优先级数值越大，优先级越高
 * FreeRTOS 中，高优先级任务可以抢占低优先级任务
 * ========================================== */
#define PRIORITY_UI         1   // UI 任务 - 最低优先级
#define PRIORITY_COMMAND    2   // 命令处理任务 - 中等优先级
#define PRIORITY_TASK       2   // Q2/Q3/Q4 任务 - 中等优先级
#define PRIORITY_MOTOR      3   // 电机/编码器任务 - 最高优先级（预留）

/* ==========================================
 * 任务堆栈大小定义
 * 
 * 单位：字（word），不是字节（byte）
 * 1 字 = 4 字节（32位 MCU）
 * ========================================== */
#define STACK_SIZE_UI       128  // UI 任务堆栈：128 字 = 512 字节
#define STACK_SIZE_COMMAND  128  // 命令任务堆栈：128 字 = 512 字节
#define STACK_SIZE_TASK     256  // Q2/Q3/Q4 堆栈：256 字 = 1024 字节

/* ==========================================
 * 任务句柄
 * 
 * 用于任务管理（删除、挂起等）
 * 目前未使用，保留供扩展
 * ========================================== */
static TaskHandle_t xUITaskHandle = NULL;       // UI 任务句柄
static TaskHandle_t xCommandTaskHandle = NULL;  // 命令任务句柄
static TaskHandle_t xQ2TaskHandle = NULL;       // Q2 任务句柄
static TaskHandle_t xQ3TaskHandle = NULL;       // Q3 任务句柄
static TaskHandle_t xQ4TaskHandle = NULL;       // Q4 任务句柄

/* ==========================================
 * 命令处理任务
 * 
 * 职责：
 * - 从命令队列接收 UI 发来的命令
 * - 执行对应的操作（启动/停止任务）
 * 
 * 为什么不直接在 UI 任务中调用 mission_start_task？
 * 1. 解耦：UI 只负责发送命令，不关心执行
 * 2. 安全：Cmd_Task 可以在更高优先级执行
 * 3. 扩展：未来可以添加更多命令处理逻辑
 * ========================================== */
void vCommandTask(void *pvParameters)
{
    Command cmd;  // 用于存储接收到的命令

    for (;;)
    {
        /* 阻塞等待命令
         * 
         * portMAX_DELAY = 永久等待
         * 直到队列中有命令才唤醒
         * 
         * 这样 Cmd_Task 不会占用 CPU
         * 只有收到命令才会运行
         */
        if (xQueueReceive(xCommandQueue, &cmd, portMAX_DELAY) == pdTRUE)
        {
            // 根据命令类型执行不同操作
            switch (cmd.type)
            {
            case CMD_START_TASK:
                // 启动指定任务
                // cmd.param = 任务编号（1-4）
                mission_start_task((uint8_t)cmd.param);
                break;

            case CMD_STOP_ALL:
                // 停止所有任务
                mission_stop_all();
                break;

            case CMD_SET_SPEED:
                // 设置速度（预留，未来扩展）
                // cmd.param = 速度值
                break;

            case CMD_SET_ANGLE:
                // 设置角度（预留，未来扩展）
                // cmd.param = 角度值
                break;

            default:
                // 未知命令，不处理
                break;
            }
        }
    }
}

/* ==========================================
 * SysTick 中断处理函数
 * 
 * FreeRTOS 需要这个中断来维护系统时间
 * 
 * 执行流程：
 * 1. 调用 FreeRTOS 的 tick 处理
 * 2. 自增系统毫秒计数
 * 
 * 注意：
 * - 这个函数由硬件定时器自动调用
 * - 每 1ms 调用一次（假设 SysTick 配置为 1kHz）
 * ========================================== */
void SysTick_Handler(void)
{
    /* 调用 FreeRTOS 的 tick 处理
     * 
     * 这个函数会：
     * - 递增 tick 计数
     * - 检查是否有任务需要切换
     * - 执行任务调度
     */
    if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
    {
        xPortSysTickHandler();  // FreeRTOS tick 处理
    }

    /* 自增系统毫秒计数
     * 
     * 用于超时检测、时间戳等
     * 在 fsm.c 中定义
     */
    system_ms_inc();
}

/* ==========================================
 * 主函数
 * 
 * 程序入口点
 * 
 * 执行流程：
 * 1. 系统初始化（时钟、外设等）
 * 2. 初始化任务管理器（创建队列、互斥量）
 * 3. 创建所有 FreeRTOS 任务
 * 4. 启动调度器
 * 5. 正常情况下不会执行到这里
 * ========================================== */
int main(void)
{
    /* 系统初始化
     * 
     * 包括：
     * - 时钟配置
     * - GPIO 初始化
     * - 定时器配置
     * - 串口初始化
     * - 等等
     * 
     * 具体实现取决于硬件平台
     */
    System_Init();

    /* 初始化任务管理器
     * 
     * 创建：
     * - 事件组
     * - 编码器队列
     * - 命令队列
     * - 传感器互斥量
     * 
     * 必须在创建任务之前调用
     */
    mission_init();

    /* ==========================================
     * 创建 FreeRTOS 任务
     * 
     * xTaskCreate 参数：
     * 1. 任务函数
     * 2. 任务名称（调试用）
     * 3. 堆栈大小（字）
     * 4. 任务参数
     * 5. 优先级
     * 6. 任务句柄（可选）
     * ========================================== */

    /* UI 任务 - 优先级最低
     * 
     * 职责：按键扫描、页面切换、显示刷新
     * 周期：20ms
     */
    xTaskCreate(
        vUITask,                 // 任务函数
        "UI_Task",               // 任务名称
        STACK_SIZE_UI,           // 堆栈大小
        NULL,                    // 参数（无）
        PRIORITY_UI,             // 优先级
        &xUITaskHandle           // 任务句柄
    );

    /* 命令处理任务 - 接收 UI 命令
     * 
     * 职责：接收命令队列，执行启动/停止
     * 模式：阻塞等待（不消耗 CPU）
     */
    xTaskCreate(
        vCommandTask,            // 任务函数
        "Cmd_Task",              // 任务名称
        STACK_SIZE_COMMAND,      // 堆栈大小
        NULL,                    // 参数
        PRIORITY_COMMAND,        // 优先级
        &xCommandTaskHandle     // 任务句柄
    );

    /* Q2 任务 - 优先级中等
     * 
     * 职责：多段循迹+直角转弯
     * 周期：10ms
     */
    xTaskCreate(
        vQ2Task,                 // 任务函数
        "Q2_Task",               // 任务名称
        STACK_SIZE_TASK,         // 堆栈大小
        NULL,                    // 参数
        PRIORITY_TASK,           // 优先级
        &xQ2TaskHandle           // 任务句柄
    );

    /* Q3 任务 - 优先级中等
     * 
     * 职责：陀螺仪转弯+循迹跨线
     * 周期：10ms
     */
    xTaskCreate(
        vQ3Task,                 // 任务函数
        "Q3_Task",               // 任务名称
        STACK_SIZE_TASK,         // 堆栈大小
        NULL,                    // 参数
        PRIORITY_TASK,           // 优先级
        &xQ3TaskHandle           // 任务句柄
    );

    /* Q4 任务 - 优先级中等
     * 
     * 职责：多圈循迹
     * 周期：10ms
     */
    xTaskCreate(
        vQ4Task,                 // 任务函数
        "Q4_Task",               // 任务名称
        STACK_SIZE_TASK,         // 堆栈大小
        NULL,                    // 参数
        PRIORITY_TASK,           // 优先级
        &xQ4TaskHandle           // 任务句柄
    );

    /* 启动调度器
     * 
     * 这个函数不会返回
     * 调度器开始管理所有任务
     * 
     * 如果有任务就绪，会立即切换过去
     */
    vTaskStartScheduler();

    /* 正常情况下不会执行到这里
     * 
     * 如果执行到这里，说明：
     * - 调度器启动失败
     * - 或者所有任务都删除了
     */
    while (1)
    {
        // 错误处理（可以点亮错误 LED）
    }
}

/* ==========================================
 * FreeRTOS 钩子函数
 * 
 * 这些函数在特定错误情况下被调用
 * 用于调试和错误诊断
 * ========================================== */

/**
 * @brief 内存分配失败钩子
 * 
 * 当 FreeRTOS 无法分配内存时调用
 * 
 * 可能原因：
 * - 堆太小
 * - 内存泄漏
 * - 任务太多
 */
void vApplicationMallocFailedHook(void)
{
    // 进入死循环，等待调试
    while (1);
}

/**
 * @brief 栈溢出钩子
 * @param xTask        发生溢出的任务句柄
 * @param pcTaskName   发生溢出的任务名称
 * 
 * 当任务栈溢出时调用
 * 
 * 可能原因：
 * - 堆栈太小
 * - 局部数组太大
 * - 递归太深
 */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    // 进入死循环，等待调试
    // 可以打印 pcTaskName 查看是哪个任务溢出
    while (1);
}
