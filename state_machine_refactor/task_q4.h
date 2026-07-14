/**
 * @file    task_q4.h
 * @brief   Q4 任务 - 多圈循迹（独立状态变量）
 * 
 * 任务流程：
 *   Q4_GYRO_TURN_1 → Q4_STRAIGHT_1 → Q4_CROSS_DETECT_1
 *      → Q4_GYRO_TURN_2 → Q4_STRAIGHT_2 → Q4_CROSS_DETECT_2
 *      → Q4_CIRCLE_CHECK → (循环或完成)
 * 
 * 与 Q3 的区别：
 * 1. 使用独立的状态变量（不复用 Q3）
 * 2. 有圈数检查，跑 4 圈后停止
 * 
 * @date    2026-07-10
 */

#ifndef __TASK_Q4_H
#define __TASK_Q4_H

#include "fsm.h"  // 包含状态机框架头文件

/**
 * @brief Q4 任务初始化
 * @param q4    Q4 任务状态机指针
 */
void Q4_Init(TaskSM *q4);

/**
 * @brief Q4 任务运行（非阻塞）
 * @param q4    Q4 任务状态机指针
 */
void Q4_Run(TaskSM *q4);

/**
 * @brief Q4 FreeRTOS 任务入口函数
 * @param pvParameters  未使用
 */
void vQ4Task(void *pvParameters);

#endif /* __TASK_Q4_H */