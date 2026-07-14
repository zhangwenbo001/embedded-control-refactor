/**
 * @file    key_example.c
 * @brief   FreeRTOS 按键框架使用示例
 * 
 * 本文件展示：
 * 1. 如何创建按键扫描任务
 * 2. 如何在其他任务中接收按键事件
 * 3. 常见的按键处理模式
 * 
 * @date    2026-07-12
 */

#include "freertos_key.h"
#include "FreeRTOS.h"
#include "task.h"

/* ==========================================
 * 示例1: 按键扫描任务
 * ========================================== */

/**
 * @brief 按键扫描任务
 * 
 * 职责：
 * - 周期调用 Key_ScanTask()
 * - 处理消抖和事件检测
 * - 发送事件到队列
 * 
 * 任务特性：
 * - 周期：10ms
 * - 优先级：1（较低）
 * - 堆栈：128 字（512 字节）
 */
void vKeyScanTask(void *pvParameters)
{
    const TickType_t xPeriod = pdMS_TO_TICKS(10);  // 10ms 周期
    TickType_t xLastWakeTime = xTaskGetTickCount();
    
    // 初始化按键框架
    Key_Init(NULL);  // 使用默认配置
    
    for (;;)
    {
        // 扫描按键（内部处理消抖和事件检测）
        Key_ScanTask();
        
        // 精确等待 10ms
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
    }
}

/* ==========================================
 * 示例2: UI 任务接收按键事件
 * ========================================== */

/**
 * @brief UI 任务
 * 
 * 职责：
 * - 等待按键事件
 * - 根据按键切换页面
 * - 刷新显示
 */
void vUITask(void *pvParameters)
{
    KeyEvent_t evt;
    
    // 当前页面
    int current_page = 0;
    
    for (;;)
    {
        // 阻塞等待按键事件（最多等 100ms）
        if (Key_WaitEvent(&evt, pdMS_TO_TICKS(100)) == pdTRUE)
        {
            switch (evt.id)
            {
            case KEY_ID_UP:
                if (evt.event == KEY_EVT_CLICK)
                {
                    // 上键单击：页面+
                    current_page++;
                    // lcd_show_page(current_page);
                }
                break;
                
            case KEY_ID_DOWN:
                if (evt.event == KEY_EVT_CLICK)
                {
                    // 下键单击：页面-
                    current_page--;
                    // lcd_show_page(current_page);
                }
                break;
                
            case KEY_ID_MID:
                if (evt.event == KEY_EVT_CLICK)
                {
                    // 中键单击：确认
                    // enter_current_page();
                }
                else if (evt.event == KEY_EVT_LONG_PRESS)
                {
                    // 中键长按：返回
                    // go_back();
                }
                break;
                
            default:
                break;
            }
        }
    }
}

/* ==========================================
 * 示例3: 控制任务接收按键事件
 * ========================================== */

/**
 * @brief 控制任务
 * 
 * 职责：
 * - 接收按键事件
 * - 启动/停止任务
 * - 调整参数
 */
void vControlTask(void *pvParameters)
{
    KeyEvent_t evt;
    int task_running = 0;
    int speed = 1000;
    
    for (;;)
    {
        // 非阻塞获取按键事件
        if (Key_GetEvent(&evt) == pdTRUE)
        {
            switch (evt.id)
            {
            case KEY_ID_MID:
                if (evt.event == KEY_EVT_CLICK)
                {
                    // 中键单击：启动/停止
                    task_running = !task_running;
                    if (task_running)
                    {
                        // mission_start_task(2);
                    }
                    else
                    {
                        // mission_stop_all();
                    }
                }
                break;
                
            case KEY_ID_UP:
                if (evt.event == KEY_EVT_LONG_PRESS)
                {
                    // 上键长按：加速
                    speed += 100;
                }
                else if (evt.event == KEY_EVT_REPEAT)
                {
                    // 上键连按：持续加速
                    speed += 50;
                }
                break;
                
            case KEY_ID_DOWN:
                if (evt.event == KEY_EVT_LONG_PRESS)
                {
                    // 下键长按：减速
                    speed -= 100;
                }
                else if (evt.event == KEY_EVT_REPEAT)
                {
                    // 下键连按：持续减速
                    speed -= 50;
                }
                break;
                
            default:
                break;
            }
        }
        
        // 让出 CPU
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/* ==========================================
 * 示例4: 自定义配置
 * ========================================== */

/**
 * @brief 使用自定义配置初始化
 * 
 * 可以调整消抖时间、长按时间等参数
 */
void key_init_custom(void)
{
    KeyConfig config = {
        .active_level = 0,              // 低电平有效
        .debounce_ms = 10,              // 10ms 消抖（更快响应）
        .click_max_ms = 150,            // 150ms 内算单击
        .double_click_gap_ms = 250,     // 250ms 内算双击
        .long_press_ms = 800,           // 800ms 算长按
        .repeat_ms = 150,               // 150ms 连按间隔
    };
    
    Key_Init(&config);
}

/* ==========================================
 * 示例5: 多任务同时接收
 * ========================================== */

/**
 * @brief 多任务同时接收按键事件
 * 
 * 两个任务都从同一个队列读取
 * 每个事件只会被一个任务接收
 */
void vTask1(void *pvParameters)
{
    KeyEvent_t evt;
    QueueHandle_t queue = Key_GetQueue();
    
    for (;;)
    {
        // 只接收上键和下键
        if (Key_WaitEvent(&evt, portMAX_DELAY) == pdTRUE)
        {
            if (evt.id == KEY_ID_UP || evt.id == KEY_ID_DOWN)
            {
                // 处理上/下键
            }
        }
    }
}

void vTask2(void *pvParameters)
{
    KeyEvent_t evt;
    
    for (;;)
    {
        // 只接收左键和右键
        if (Key_WaitEvent(&evt, portMAX_DELAY) == pdTRUE)
        {
            if (evt.id == KEY_ID_LEFT || evt.id == KEY_ID_RIGHT)
            {
                // 处理左/右键
            }
        }
    }
}

/* ==========================================
 * 任务创建示例
 * ========================================== */

/**
 * @brief 创建所有按键相关任务
 * 
 * 在 main() 中调用
 */
void create_key_tasks(void)
{
    // 按键扫描任务 - 优先级1，周期10ms
    xTaskCreate(
        vKeyScanTask,
        "KeyScan",
        128,        // 512 字节堆栈
        NULL,
        1,          // 优先级
        NULL
    );
    
    // UI 任务 - 优先级2
    xTaskCreate(
        vUITask,
        "UI_Task",
        256,        // 1024 字节堆栈
        NULL,
        2,
        NULL
    );
    
    // 控制任务 - 优先级2
    xTaskCreate(
        vControlTask,
        "Ctrl_Task",
        256,
        NULL,
        2,
        NULL
    );
}