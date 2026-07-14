/**
 * @file    task_q2.h
 * @brief   Q2 任务 - 多段循迹+直角转弯
 * 
 * 任务流程：
 *   Q2_STRAIGHT → Q2_TURN_LEFT → Q2_TURN_RIGHT
 *      → Q2_STRAIGHT_AGAIN → Q2_FINISH
 * 
 * 功能：
 * - 直行检测黑线
 * - 左转 90 度
 * - 右转 90 度
 * - 转弯后直行
 * - 任务完成
 * 
 * @date    2026-07-10
 */

#ifndef __TASK_Q2_H
#define __TASK_Q2_H

#include "fsm.h"  // 包含状态机框架头文件

/**
 * @brief Q2 任务初始化
 * @param q2    Q2 任务状态机指针
 * 
 * 操作：
 * 1. 重置状态机
 * 2. 设置初始状态为 Q2_STRAIGHT
 * 3. 初始化 PID 参数
 * 4. 启动超时计时
 */
void Q2_Init(TaskSM *q2);

/**
 * @brief Q2 任务运行（非阻塞）
 * @param q2    Q2 任务状态机指针
 * 
 * 关键特性：
 * - 每次调用只执行一个状态
 * - 无论条件是否满足，都立即返回
 * - 不使用 while 等待
 * 
 * 调用方式：
 * 在 10ms 定时任务中周期调用
 */
void Q2_Run(TaskSM *q2);

/**
 * @brief Q2 FreeRTOS 任务入口函数
 * @param pvParameters  未使用
 * 
 * 任务特性：
 * - 周期：10ms
 * - 优先级：2（中等）
 * - 堆栈：256 字
 */
void vQ2Task(void *pvParameters);

#endif /* __TASK_Q2_H */