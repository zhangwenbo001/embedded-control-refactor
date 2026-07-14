/**
 * @file    task_ui.h
 * @brief   UI 任务 - 按键扫描+串口屏刷新
 * 
 * 职责：
 * - 扫描按键，检测用户操作
 * - 管理页面切换（状态机）
 * - 刷新串口屏显示
 * - 发送命令给 Cmd_Task（通过队列）
 * 
 * 特点：
 * - 优先级最低，不影响电机控制
 * - 非阻塞设计
 * 
 * @date    2026-07-10
 */

#ifndef __TASK_UI_H
#define __TASK_UI_H

#include "fsm.h"  // 包含状态机框架头文件

/* ==========================================
 * UI 页面枚举
 * ========================================== */

/**
 * @brief 页面类型
 * 
 * 页面切换流程：
 * DEFAULT_PAGE → PID_PAGE → SET_PAGE → PARAMETER_PAGE
 *                ↓
 *           DISTANCE_PAGE
 */
typedef enum {
    UI_PAGE_DEFAULT = 0,    // 默认主页 - 显示基本状态
    UI_PAGE_PID,            // PID 参数页 - 调整 PID 参数
    UI_PAGE_DISTANCE,       // 距离参数页 - 调整距离参数
    UI_PAGE_SET,            // 设置页 - 系统设置
    UI_PAGE_PARAMETER,      // 详细参数页 - 显示详细参数
} UIPage;

/* ==========================================
 * UI 事件枚举
 * ========================================== */

/**
 * @brief UI 事件类型
 * 
 * 由按键扫描产生，传递给事件处理函数
 */
typedef enum {
    UI_EVT_NONE = 0,        // 无事件
    UI_EVT_ENTER,           // 确认/进入 键按下
    UI_EVT_QUIT,            // 返回 键按下
    UI_EVT_MOTOR_TOGGLE,    // 电机开关 键按下
    UI_EVT_LONG_PRESS_ADD,  // 长按加 键（选择任务+）
    UI_EVT_LONG_PRESS_SUB,  // 长按减 键（选择任务-）
} UIEvent;

/* ==========================================
 * UI 状态结构体
 * ========================================== */

/**
 * @brief UI 状态机状态
 * 
 * 存储 UI 任务的运行时状态
 */
typedef struct {
    UIPage  page;           // 当前显示的页面
    UIEvent pending_event;  // 待处理的事件
    int     motor_running;  // 电机是否在运行（0=停止，1=运行）
    int     selected_task;  // 当前选中的任务编号（1-4）
} UIState;

/* ==========================================
 * API 函数声明
 * ========================================== */

/**
 * @brief UI 初始化
 * @param ui    UI 状态指针
 * 
 * 设置初始页面和状态
 */
void UI_Init(UIState *ui);

/**
 * @brief UI 运行（非阻塞）
 * @param ui    UI 状态指针
 * 
 * 处理待处理事件，更新显示
 */
void UI_Run(UIState *ui);

/**
 * @brief UI FreeRTOS 任务入口函数
 * @param pvParameters  未使用
 * 
 * 任务特性：
 * - 周期：20ms（按键消抖）
 * - 优先级：1（最低）
 */
void vUITask(void *pvParameters);

#endif /* __TASK_UI_H */
