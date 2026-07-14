/**
 * @file    task_q3.h
 * @brief   Q3 任务 - 陀螺仪转弯+循迹跨线
 * 
 * 任务流程：
 *   Q3_GYRO_TURN_1 → Q3_STRAIGHT_1 → Q3_CROSS_DETECT_1
 *      → Q3_GYRO_TURN_2 → Q3_STRAIGHT_2 → Q3_CROSS_DETECT_2
 *      → Q3_FINISH
 * 
 * 功能：
 * - 使用陀螺仪精确转弯
 * - 直行过线
 * - 检测斑马线（跨线计数）
 * 
 * @date    2026-07-10
 */

#ifndef __TASK_Q3_H
#define __TASK_Q3_H

#include "fsm.h"  // 包含状态机框架头文件

/**
 * @brief Q3 任务初始化
 * @param q3    Q3 任务状态机指针
 * 
 * 操作：
 * 1. 重置状态机
 * 2. 设置初始状态为 Q3_GYRO_TURN_1
 * 3. 初始化 PID 参数
 * 4. 启动电机
 * 5. 启动超时计时
 */
void Q3_Init(TaskSM *q3);

/**
 * @brief Q3 任务运行（非阻塞）
 * @param q3    Q3 任务状态机指针
 * 
 * 关键特性：
 * - 每次调用只执行一个状态
 * - 不使用 while 循环等待
 */
void Q3_Run(TaskSM *q3);

/**
 * @brief Q3 FreeRTOS 任务入口函数
 * @param pvParameters  未使用
 * 
 * 任务特性：
 * - 周期：10ms
 * - 优先级：2（中等）
 */
void vQ3Task(void *pvParameters);

#endif /* __TASK_Q3_H */