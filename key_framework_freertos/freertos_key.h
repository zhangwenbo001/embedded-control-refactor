/**
 * @file    freertos_key.h
 * @brief   FreeRTOS 按键框架 - 头文件
 * 
 * 设计目标：
 * 1. 使用队列传递按键事件，不丢失
 * 2. 支持消抖、单击、双击、长按
 * 3. 多任务可以同时接收按键事件
 * 4. 非阻塞设计，不卡死系统
 * 
 * 架构：
 * ┌─────────────────┐
 * │  Key_Task       │  10ms 周期扫描
 * │  (按键扫描+消抖) │
 * └────────┬────────┘
 *          │ xQueueSend (按键事件)
 *          ▼
 * ┌─────────────────┐
 * │  消费者任务      │  xQueueReceive
 * │  (UI/控制任务)   │
 * └─────────────────┘
 * 
 * @date    2026-07-12
 */

#ifndef __FREERTOS_KEY_H
#define __FREERTOS_KEY_H

/* ==========================================
 * 头文件包含
 * ========================================== */
#include <stdint.h>     // uint8_t, uint16_t, uint32_t
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

/* ==========================================
 * 宏定义
 * ========================================== */

#define KEY_QUEUE_LENGTH    16      // 按键事件队列深度

/* ==========================================
 * 按键编号定义
 * ========================================== */
typedef enum {
    KEY_ID_UP = 0,      // 上键
    KEY_ID_DOWN,        // 下键
    KEY_ID_LEFT,        // 左键
    KEY_ID_RIGHT,       // 右键
    KEY_ID_MID,         // 中键
    KEY_ID_MAX          // 按键数量
} KeyID;

/* ==========================================
 * 按键事件定义
 * ========================================== */
typedef enum {
    KEY_EVT_NONE = 0,           // 无事件
    KEY_EVT_CLICK,              // 单击
    KEY_EVT_DOUBLE_CLICK,       // 双击
    KEY_EVT_LONG_PRESS,         // 长按（按下时触发）
    KEY_EVT_LONG_RELEASE,       // 长按松开
    KEY_EVT_REPEAT,             // 连按（长按后持续触发）
} KeyEvent;

/* ==========================================
 * 按键事件结构体
 * 
 * 通过队列传递给消费者任务
 * ========================================== */
typedef struct {
    KeyID       id;         // 按键编号
    KeyEvent    event;      // 事件类型
    uint32_t    tick;       // 事件发生时的 tick
} KeyEvent_t;

/* ==========================================
 * 按键配置结构体
 * ========================================== */
typedef struct {
    uint8_t     active_level;           // 有效电平（0=低电平有效，1=高电平有效）
    uint16_t    debounce_ms;            // 消抖时间
    uint16_t    click_max_ms;           // 单击最长时间
    uint16_t    double_click_gap_ms;    // 双击间隔时间
    uint16_t    long_press_ms;          // 长按判定时间
    uint16_t    repeat_ms;              // 连按间隔时间
} KeyConfig;

/* ==========================================
 * API 函数声明
 * ========================================== */

/**
 * @brief 初始化按键框架
 * @param config    按键配置（NULL 使用默认配置）
 * @return          pdTRUE=成功, pdFALSE=失败
 * 
 * 操作：
 * 1. 创建按键事件队列
 * 2. 初始化按键状态
 * 3. 设置默认配置
 */
BaseType_t Key_Init(const KeyConfig *config);

/**
 * @brief 按键扫描任务（周期调用）
 * 
 * 应在 FreeRTOS 任务中周期调用（建议 10ms）
 * 
 * 功能：
 * 1. 读取所有按键状态
 * 2. 消抖处理
 * 3. 检测单击/双击/长按
 * 4. 发送事件到队列
 */
void Key_ScanTask(void);

/**
 * @brief 获取按键事件（非阻塞）
 * @param evt       输出参数，存储事件
 * @return          pdTRUE=有事件, pdFALSE=无事件
 * 
 * 用法：
 * KeyEvent_t evt;
 * if (Key_GetEvent(&evt)) {
 *     switch (evt.id) {
 *         case KEY_ID_UP: ...
 *     }
 * }
 */
BaseType_t Key_GetEvent(KeyEvent_t *evt);

/**
 * @brief 获取按键事件（阻塞）
 * @param evt       输出参数，存储事件
 * @param timeout   超时时间（tick）
 * @return          pdTRUE=有事件, pdFALSE=超时
 * 
 * 用法：
 * KeyEvent_t evt;
 * if (Key_WaitEvent(&evt, pdMS_TO_TICKS(100))) {
 *     // 处理事件
 * }
 */
BaseType_t Key_WaitEvent(KeyEvent_t *evt, TickType_t timeout);

/**
 * @brief 获取按键队列句柄
 * @return          按键事件队列句柄
 * 
 * 用于直接操作队列（高级用法）
 */
QueueHandle_t Key_GetQueue(void);

#endif /* __FREERTOS_KEY_H */