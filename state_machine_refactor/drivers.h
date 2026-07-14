/**
 * @file    drivers.h
 * @brief   硬件驱动接口声明
 * 
 * 本文件统一声明所有底层硬件驱动函数
 * 实际项目中这些函数由对应的驱动模块实现
 * 
 * 例如：
 * - hw_motor.c 实现 stop_motor()、set_all_motor()
 * - hw_tracing.c 实现循迹传感器相关函数
 * - hw_jy901s.c 实现陀螺仪相关函数
 * 
 * @date    2026-07-10
 */

#ifndef __DRIVERS_H
#define __DRIVERS_H

/* ==========================================
 * 电机控制函数
 * ========================================== */

/**
 * @brief 停止所有电机
 * 
 * 将左右电机 PWM 设为 0
 * 用于紧急停止或任务完成
 */
extern void stop_motor(void);

/**
 * @brief 设置左右电机速度
 * @param left  左电机 PWM 值（-1000~1000，负值反转）
 * @param right 右电机 PWM 值（-1000~1000，负值反转）
 * 
 * 用法：
 * set_all_motor(1000, 1000);   // 前进
 * set_all_motor(-1000, -1000); // 后退
 * set_all_motor(1000, -1000);  // 原地右转
 */
extern void set_all_motor(int left, int right);

/* ==========================================
 * PID 控制函数
 * ========================================== */

/**
 * @brief 角度控制（保持指定角度）
 * @param target  目标角度（度）
 * 
 * 使用 PID 算法控制小车保持指定角度
 * 用于直行时保持方向
 */
extern void angle_control(float target);

/**
 * @brief 位置控制（循迹+角度）
 * 
 * 结合循迹和角度控制
 * 用于需要同时控制位置和方向的场景
 */
extern void position_control(void);

/**
 * @brief 陀螺仪控制（转到指定角度）
 * @param speed   转弯速度（PWM 值）
 * @param target  目标角度（度）
 * 
 * 使用陀螺仪反馈，精确控制转弯角度
 * 用于直角转弯等精确角度控制
 */
extern void gyro_control(int speed, float target);

/**
 * @brief 初始化角度 PID 参数
 * 
 * 重置角度 PID 控制器的积分项和微分项
 * 在状态切换时调用
 */
extern void angle_pid_init(void);

/**
 * @brief 初始化循迹 PID 参数
 * 
 * 重置循迹 PID 控制器
 * 在状态切换时调用
 */
extern void tracing_pid_init(void);

/**
 * @brief 初始化陀螺仪 PID 参数
 * 
 * 重置陀螺仪 PID 控制器
 * 在状态切换时调用
 */
extern void gyro_pid_init(void);

/* ==========================================
 * 传感器相关函数
 * ========================================== */

/**
 * @brief 设置提示标志
 * @param flag  标志值（1=触发提示，0=清除提示）
 * 
 * 用于控制蜂鸣器、LED 等提示设备
 * 例如：检测到黑线时提醒
 */
extern void remind_flag_set(int flag);

/* ==========================================
 * UI 显示函数
 * ========================================== */

/**
 * @brief 按键扫描
 * 
 * 扫描按键状态，检测按下事件
 * 在 UI 任务中周期调用（20ms）
 */
extern void key_scan(void);

/**
 * @brief 获取按键事件
 * @return      按键事件编号（0=无事件，1-5=不同按键）
 * 
 * 用法：
 * key_scan();
 * int evt = key_get_event();
 * if (evt == 1) { /* 确认键 */ }
 */
extern int key_get_event(void);

/**
 * @brief 显示指定页面
 * @param page  页面编号
 * 
 * 切换串口屏显示的页面
 */
extern void lcd_show_page(int page);

/**
 * @brief 更新显示内容
 * 
 * 刷新当前页面的数据显示
 * 在 UI 任务中周期调用
 */
extern void lcd_update_display(void);

#endif /* __DRIVERS_H */