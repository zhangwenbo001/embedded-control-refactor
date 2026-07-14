/**
 * @file    fsm.h
 * @brief   非阻塞状态机框架 - 头文件
 * 
 * 设计原则：
 * 1. 每个状态 case 执行完后立即 return，不阻塞
 * 2. 条件满足才切状态，不满足就下次再试
 * 3. 所有等待都加上超时保护，防止死机
 * 4. 每个任务一个独立的状态变量，互不干扰
 * 
 * FreeRTOS 通信对象：
 * - EventGroup：发送控制事件（启动/停止/超时）
 * - Queue：传递数据（编码器、命令）
 * - Mutex：保护共享数据（传感器）
 * 
 * @author  refactored from original project
 * @date    2026-07-10
 */

#ifndef __FSM_H
#define __FSM_H

/* ==========================================
 * FreeRTOS 头文件包含
 * ========================================== */
#include "FreeRTOS.h"      // FreeRTOS 核心头文件
#include "task.h"          // 任务管理 API
#include "event_groups.h"  // 事件组 API
#include "queue.h"         // 队列 API
#include "semphr.h"        // 信号量/互斥量 API

/* ==========================================
 * 系统事件位定义
 * 
 * 用于 EventGroup，每个位表示一个事件
 * 位运算：(1 << n) 表示第 n 位为 1
 * ========================================== */
#define EVT_TASK_START_Q2   (1 << 0)  // 启动 Q2 任务
#define EVT_TASK_START_Q3   (1 << 1)  // 启动 Q3 任务
#define EVT_TASK_START_Q4   (1 << 2)  // 启动 Q4 任务
#define EVT_TASK_STOP       (1 << 3)  // 停止所有任务
#define EVT_TIMEOUT         (1 << 4)  // 任务超时通知

/* 全局事件组句柄 - 所有任务共享同一个事件组 */
extern EventGroupHandle_t xSystemEventGroup;

/* ==========================================
 * FreeRTOS 通信对象定义
 * ========================================== */

/**
 * @brief 编码器数据结构 - 用于队列传递
 * 
 * 编码器中断产生数据，通过队列传递给任务
 * 这样避免了中断直接操作任务变量的竞态问题
 */
#define ENCODER_QUEUE_LENGTH   32  // 队列深度，可存32条数据
typedef struct {
    int16_t left_count;     // 左轮编码器脉冲计数
    int16_t right_count;    // 右轮编码器脉冲计数
    uint32_t timestamp;     // 时间戳（毫秒），用于计算速度
} EncoderData;

/* 编码器队列句柄 - ISR写，任务读 */
extern QueueHandle_t xEncoderQueue;

/**
 * @brief 命令类型枚举 - UI任务发送给控制任务
 */
#define CMD_QUEUE_LENGTH       16  // 命令队列深度
typedef enum {
    CMD_NONE = 0,       // 空命令
    CMD_START_TASK,     // 启动任务，参数：任务编号(1-4)
    CMD_STOP_ALL,       // 停止所有任务
    CMD_SET_SPEED,      // 设置速度，参数：速度值（预留）
    CMD_SET_ANGLE,      // 设置角度，参数：角度值（预留）
} CommandType;

/**
 * @brief 命令结构体 - 包含命令类型和参数
 */
typedef struct {
    CommandType type;   // 命令类型
    int32_t     param;  // 命令参数（根据 type 解释）
} Command;

/* 命令队列句柄 - UI写，Cmd_Task读 */
extern QueueHandle_t xCommandQueue;

/* 传感器互斥量句柄 - 保护共享传感器数据 */
extern SemaphoreHandle_t xSensorMutex;

/**
 * @brief 传感器数据结构 - 多任务共享
 * 
 * 由互斥量保护，同一时刻只有一个任务能读写
 */
typedef struct {
    float   angle;          // 陀螺仪角度（度）
    int     tracing_data;   // 循迹传感器值（255=白，其他=黑）
    int     left_encoder;   // 左轮编码器累计值
    int     right_encoder;  // 右轮编码器累计值
} SensorData;

/* 共享传感器数据实例 */
extern SensorData shared_sensor;

/* ==========================================
 * 状态定义 - 使用 #define 定义，避免 union 冲突
 * 
 * 每个任务的状态值范围不同：
 * - 通用：0-9
 * - Q2：10-19
 * - Q3：20-29
 * - Q4：30-39
 * ========================================== */

/* 通用状态（所有任务共用） */
#define TASK_IDLE   0   // 空闲状态，未运行
#define TASK_ERROR  1   // 错误状态

/* Q2 任务状态 - 多段循迹+直角转弯 */
#define Q2_STRAIGHT       10  // 直行，检测黑线
#define Q2_TURN_LEFT      11  // 左转
#define Q2_TURN_RIGHT     12  // 右转
#define Q2_STRAIGHT_AGAIN 13  // 转弯后再次直行
#define Q2_CROSSROAD      14  // 十字路口处理
#define Q2_FINISH         19  // 任务完成

/* Q3 任务状态 - 陀螺仪转弯+循迹跨线 */
#define Q3_GYRO_TURN_1    20  // 第一次陀螺仪转弯（转到-36度）
#define Q3_STRAIGHT_1     21  // 第一次直行过线
#define Q3_CROSS_DETECT_1 22  // 第一次跨线检测（走斑马线）
#define Q3_GYRO_TURN_2    23  // 第二次陀螺仪转弯（转到-144度）
#define Q3_STRAIGHT_2     24  // 第二次直行过线
#define Q3_CROSS_DETECT_2 25  // 第二次跨线检测
#define Q3_FINISH         29  // 任务完成

/* Q4 任务状态 - 多圈循迹（独立于Q3） */
#define Q4_GYRO_TURN_1    30  // 第一次陀螺仪转弯
#define Q4_STRAIGHT_1     31  // 第一次直行过线
#define Q4_CROSS_DETECT_1 32  // 第一次跨线检测
#define Q4_GYRO_TURN_2    33  // 第二次陀螺仪转弯
#define Q4_STRAIGHT_2     34  // 第二次直行过线
#define Q4_CROSS_DETECT_2 35  // 第二次跨线检测
#define Q4_CIRCLE_CHECK   36  // 圈数检查（跑4圈）
#define Q4_FINISH         39  // 任务完成

/* 状态类型 - 使用 int，方便统一处理 */
typedef int TaskState;

/* ==========================================
 * 超时监视器结构体
 * 
 * 每个状态机任务都带一个超时监视器
 * 如果条件长时间不满足，超时后强制退出
 * ========================================== */
typedef struct {
    uint32_t start_time;    // 开始等待的时刻（毫秒）
    uint32_t timeout_ms;    // 超时时限（毫秒）
    bool     enabled;       // 是否启用超时功能
} TimeoutWatch;

/* ==========================================
 * 单任务状态机结构体
 * 
 * 每个任务（Q2/Q3/Q4）都有一个独立的实例
 * 包含状态、超时、里程计等运行时数据
 * ========================================== */
typedef struct {
    TaskState   state;          // 当前状态（使用 int，避免 union 问题）
    TimeoutWatch timeout;       // 超时监视器
    uint32_t    odometry;       // 里程计累计值（来自编码器队列）
    uint8_t     step_count;     // 跨线计数（走斑马线时使用）
    uint8_t     circle_num;     // 圈数计数（Q4 多圈任务使用）
    bool        is_running;     // 任务是否正在运行（由 Cmd_Task 统一控制）
} TaskSM;

/* ==========================================
 * 全局状态机管理器
 * 
 * 包含所有任务的状态机实例
 * 通过 mission.q2、mission.q3 等访问
 * ========================================== */
typedef struct {
    TaskSM q1;          // Q1 任务状态机（简单任务）
    TaskSM q2;          // Q2 任务状态机（循迹转弯）
    TaskSM q3;          // Q3 任务状态机（陀螺仪跨线）
    TaskSM q4;          // Q4 任务状态机（多圈循迹）
    uint8_t current_task;  // 当前运行的任务编号（0=无，1-4=Q1-Q4）
} MissionManager;

/* 全局任务管理器实例 */
extern MissionManager mission;

/* ==========================================
 * API 函数声明
 * ========================================== */

/**
 * @brief 初始化单个任务状态机
 * @param sm    任务状态机指针
 * 
 * 将状态设为 TASK_IDLE，清零所有计数器
 */
void task_sm_init(TaskSM *sm);

/**
 * @brief 启动超时计时
 * @param tw    超时监视器指针
 * @param ms    超时时限（毫秒）
 * 
 * 记录当前时刻，设置超时时间
 */
void timeout_start(TimeoutWatch *tw, uint32_t ms);

/**
 * @brief 检查是否超时
 * @param tw    超时监视器指针
 * @return      true=已超时, false=未超时
 * 
 * 如果超时，自动禁用计时器
 */
bool timeout_is_expired(TimeoutWatch *tw);

/**
 * @brief 停止超时计时
 * @param tw    超时监视器指针
 */
void timeout_stop(TimeoutWatch *tw);

/**
 * @brief 获取系统毫秒数
 * @return      系统启动后的毫秒数
 * 
 * 由 SysTick 中断自增，读取时保证原子性
 */
uint32_t get_system_ms(void);

/**
 * @brief 系统时间自增（在 SysTick 中断中调用）
 * 
 * 每 1ms 调用一次，系统_time 递增
 */
void system_ms_inc(void);

/**
 * @brief 初始化整个任务管理器
 * 
 * 创建事件组、队列、互斥量
 * 初始化所有任务状态机
 */
void mission_init(void);

/**
 * @brief 启动指定任务
 * @param task_num  任务编号 (1-4)
 * 
 * 先停止当前任务，再启动新任务
 * 通过事件组通知对应任务开始运行
 */
void mission_start_task(uint8_t task_num);

/**
 * @brief 停止所有任务
 * 
 * 重置所有状态机，发送停止事件
 */
void mission_stop_all(void);

/**
 * @brief 获取当前角度（线程安全）
 * @return      当前角度值
 * 
 * 通过互斥量保护，多任务安全读取
 */
float get_sensor_angle(void);

/**
 * @brief 获取循迹传感器数据（线程安全）
 * @return      循迹传感器值（255=白，其他=黑）
 * 
 * 通过互斥量保护，多任务安全读取
 */
int get_sensor_tracing(void);

/**
 * @brief 更新传感器数据（线程安全）
 * @param data  新的传感器数据
 * 
 * 从中断或专门的采集任务调用
 */
void update_sensor_data(SensorData *data);

/**
 * @brief 从编码器队列读取数据
 * @param data  输出参数，存储读取到的数据
 * @return      pdTRUE=成功, pdFALSE=队列为空
 * 
 * 非阻塞读取，每次只读一条
 */
BaseType_t receive_encoder_data(EncoderData *data);

/**
 * @brief 从命令队列读取命令
 * @param cmd   输出参数，存储读取到的命令
 * @return      pdTRUE=成功, pdFALSE=队列为空
 */
BaseType_t receive_command(Command *cmd);

/**
 * @brief 发送命令到命令队列
 * @param type  命令类型
 * @param param 命令参数
 * 
 * UI 任务调用，发送给 Cmd_Task 执行
 */
void send_command(CommandType type, int32_t param);

#endif /* __FSM_H */