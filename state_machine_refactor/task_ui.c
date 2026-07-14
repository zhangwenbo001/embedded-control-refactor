/**
 * @file    task_ui.c
 * @brief   UI 任务 - 按键扫描+串口屏刷新（非阻塞版本）
 * 
 * 职责：
 * - 扫描按键，检测用户操作
 * - 管理页面切换（状态机）
 * - 刷新串口屏显示
 * - 发送命令给 Cmd_Task（通过队列）
 * 
 * 关键设计：
 * - 使用命令队列解耦 UI 和控制任务
 * - UI 不直接调用 mission_start_task/stop
 * - 而是通过 send_command() 发送命令
 * 
 * @date    2026-07-10
 */

#include "task_ui.h"  // 包含本任务头文件
#include "drivers.h"  // 包含硬件驱动声明

/* ==========================================
 * 静态变量
 * ========================================== */

/**
 * UI 状态机实例
 * 
 * 使用 static 限制作用域
 * 只在本文件内使用
 */
static UIState ui_state;

/* ==========================================
 * 内部函数
 * ========================================== */

/**
 * @brief UI 初始化
 * @param ui    UI 状态指针
 * 
 * 设置初始状态：
 * - 页面：默认主页
 * - 事件：无
 * - 电机：停止
 * - 选中任务：Q2（默认）
 */
void UI_Init(UIState *ui)
{
    ui->page = UI_PAGE_DEFAULT;     // 初始页面：默认主页
    ui->pending_event = UI_EVT_NONE; // 无待处理事件
    ui->motor_running = 0;          // 电机停止
    ui->selected_task = 2;          // 默认选中 Q2 任务
}

/**
 * @brief 事件处理函数
 * @param ui    UI 状态指针
 * @param evt   要处理的事件
 * 
 * 根据事件类型和当前页面，执行相应操作
 * 
 * 页面切换逻辑：
 * - ENTER：进入下一级页面
 * - QUIT：返回上一级页面
 * - MOTOR_TOGGLE：启动/停止任务
 * - LONG_PRESS_ADD/SUB：选择任务编号
 */
static void UI_HandleEvent(UIState *ui, UIEvent evt)
{
    switch (evt)
    {
    /* ===========================================
     * 确认/进入 键
     * =========================================== */
    case UI_EVT_ENTER:
        switch (ui->page)
        {
        case UI_PAGE_DEFAULT:
            // 默认页 → PID 页
            ui->page = UI_PAGE_PID;
            break;
        case UI_PAGE_PID:
        case UI_PAGE_DISTANCE:
            // PID/距离页 → 设置页
            ui->page = UI_PAGE_SET;
            break;
        case UI_PAGE_SET:
            // 设置页 → 详细参数页
            ui->page = UI_PAGE_PARAMETER;
            break;
        default:
            break;
        }
        break;

    /* ===========================================
     * 返回 键
     * =========================================== */
    case UI_EVT_QUIT:
        switch (ui->page)
        {
        case UI_PAGE_SET:
        case UI_PAGE_PID:
        case UI_PAGE_DISTANCE:
            // 返回主页，并停止任务
            ui->page = UI_PAGE_DEFAULT;
            ui->motor_running = 0;
            send_command(CMD_STOP_ALL, 0);  // 通过队列发送停止命令
            break;
        case UI_PAGE_PARAMETER:
            // 详细参数页 → 设置页
            ui->page = UI_PAGE_SET;
            break;
        default:
            break;
        }
        break;

    /* ===========================================
     * 电机开关 键
     * =========================================== */
    case UI_EVT_MOTOR_TOGGLE:
        ui->motor_running = !ui->motor_running;  // 切换运行状态
        
        if (ui->motor_running)
        {
            // 启动选中的任务（通过队列发送命令）
            send_command(CMD_START_TASK, ui->selected_task);
        }
        else
        {
            // 停止所有任务
            send_command(CMD_STOP_ALL, 0);
        }
        break;

    /* ===========================================
     * 长按加 键 - 选择下一个任务
     * =========================================== */
    case UI_EVT_LONG_PRESS_ADD:
        if (ui->selected_task < 4)
            ui->selected_task++;  // 任务编号 +1（最大 4）
        break;

    /* ===========================================
     * 长按减 键 - 选择上一个任务
     * =========================================== */
    case UI_EVT_LONG_PRESS_SUB:
        if (ui->selected_task > 1)
            ui->selected_task--;  // 任务编号 -1（最小 1）
        break;

    default:
        break;
    }
}

/**
 * @brief UI 运行（非阻塞）
 * @param ui    UI 状态指针
 * 
 * 执行流程：
 * 1. 检查是否有待处理事件
 * 2. 如果有，处理事件
 * 3. 更新显示
 */
void UI_Run(UIState *ui)
{
    // 检查是否有待处理事件
    if (ui->pending_event != UI_EVT_NONE)
    {
        UI_HandleEvent(ui, ui->pending_event);  // 处理事件
        ui->pending_event = UI_EVT_NONE;        // 清除事件
    }

    // 更新显示
    lcd_show_page(ui->page);        // 切换页面
    lcd_update_display();           // 刷新显示内容
}

/**
 * @brief UI FreeRTOS 任务入口函数
 * @param pvParameters  未使用
 * 
 * 任务特性：
 * - 周期：20ms（用于按键消抖）
 * - 优先级：1（最低）
 * 
 * 执行流程：
 * 1. 初始化 UI
 * 2. 进入无限循环
 * 3. 扫描按键
 * 4. 转换按键事件为 UI 事件
 * 5. 运行 UI 状态机
 * 6. 等待 20ms
 */
void vUITask(void *pvParameters)
{
    const TickType_t xPeriod = pdMS_TO_TICKS(20);  // 20ms 周期
    TickType_t xLastWakeTime = xTaskGetTickCount();

    UI_Init(&ui_state);  // 初始化 UI

    for (;;)
    {
        // 扫描按键
        key_scan();
        int key_evt = key_get_event();  // 获取按键事件

        // 将按键事件转换为 UI 事件
        switch (key_evt)
        {
        case 1:  // 确认键
            ui_state.pending_event = UI_EVT_ENTER;
            break;
        case 2:  // 返回键
            ui_state.pending_event = UI_EVT_QUIT;
            break;
        case 3:  // 电机开关
            ui_state.pending_event = UI_EVT_MOTOR_TOGGLE;
            break;
        case 4:  // 长按加
            ui_state.pending_event = UI_EVT_LONG_PRESS_ADD;
            break;
        case 5:  // 长按减
            ui_state.pending_event = UI_EVT_LONG_PRESS_SUB;
            break;
        default:
            break;
        }

        // 运行 UI 状态机
        UI_Run(&ui_state);

        // 精确等待 20ms
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
    }
}
