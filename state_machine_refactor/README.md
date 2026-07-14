# FreeRTOS 非阻塞状态机重构

基于 FreeRTOS 的嵌入式任务调度架构，适用于多任务实时控制系统。

## 文件结构

```
state_machine_refactor/
├── fsm.h              # 状态机框架定义（状态、结构体、API）
├── fsm.c              # 状态机框架实现
├── drivers.h          # 硬件驱动接口声明（统一extern）
├── task_q2.h          # Q2任务头文件
├── task_q2.c          # Q2任务实现（多段循迹+转弯）
├── task_q3.h          # Q3任务头文件
├── task_q3.c          # Q3任务实现（陀螺仪转弯+跨线）
├── task_q4.h          # Q4任务头文件
├── task_q4.c          # Q4任务实现（多圈循迹）
├── task_ui.h          # UI任务头文件
├── task_ui.c          # UI任务实现（按键+显示）
├── main_freertos.c    # FreeRTOS主函数示例
└── README.md          # 本文件
```

## 核心改进点

### 1. 非阻塞状态机

**原代码（阻塞）：**

```c
while (!(tracing_data_O != 255 && odometry_sum > 1000))
{
    angle_control(target_angle);  // 卡死在这里
}
```

**重构后（非阻塞）：**

```c
case Q2_STRAIGHT:
    angle_control(target_angle);  // 每次只执行一步

    if (tracing != 255 && q2->odometry > 1000)
    {
        q2->state = Q2_TURN_LEFT;  // 条件满足才切状态
    }
    break;  // 立即退出，不等待
```

**效果：** 系统不再被单个任务卡死，按键、显示都能正常响应。

### 2. 状态变量隔离

**原代码（Q4复用Q3）：**

```c
// Q4的代码里用的是Q3的状态变量！
State_Machine.Q3_State = Q3_STATE_1;  // Q4改了Q3的状态
```

**重构后（独立状态）：**

```c
// Q3和Q4使用独立的状态值，互不干扰
TaskSM q3;  // q3.state = Q3_GYRO_TURN_1 (值=20)
TaskSM q4;  // q4.state = Q4_GYRO_TURN_1 (值=30)
```

### 3. 超时保护

**原代码（无超时）：**

```c
while (!(get_angle() >= -36.5 && get_angle() <= -35.5))
{
    gyro_control(200, target_angle);  // 传感器故障就永久卡死
}
```

**重构后（有超时）：**

```c
if (timeout_is_expired(&q3->timeout))
{
    stop_motor();
    q3->state = TASK_IDLE;
    xEventGroupSetBits(xSystemEventGroup, EVT_TIMEOUT);
    return;  // 超时退出，系统不死机
}
```

### 4. 任务间通信（FreeRTOS 通信对象）

使用多种 FreeRTOS 通信对象实现任务间解耦：

#### 事件组 - 发送控制事件

```c
// UI任务发送启动事件
xEventGroupSetBits(xSystemEventGroup, EVT_TASK_START_Q2);

// Q2任务等待事件
EventBits_t events = xEventGroupWaitBits(
    xSystemEventGroup,
    EVT_TASK_START_Q2 | EVT_TASK_STOP,
    pdTRUE, pdFALSE, 0
);
```

#### 队列 - 传递数据

```c
// 编码器中断发送数据
EncoderData enc = {.left_count = 100, .right_count = 98};
xQueueSendFromISR(xEncoderQueue, &enc, NULL);

// 任务接收数据
EncoderData recv;
xQueueReceive(xEncoderQueue, &recv, 0);

// UI发送命令给控制任务
Command cmd = {.type = CMD_START_TASK, .param = 2};
xQueueSend(xCommandQueue, &cmd, pdMS_TO_TICKS(10));
```

#### 互斥量 - 保护共享数据

```c
// 获取互斥量后访问共享数据
if (xSemaphoreTake(xSensorMutex, pdMS_TO_TICKS(10)) == pdTRUE)
{
    float angle = shared_sensor.angle;  // 安全读取
    xSemaphoreGive(xSensorMutex);
}
```

## 任务划分

| 任务     | 职责                | 周期     | 优先级   |
| -------- | ------------------- | -------- | -------- |
| UI_Task  | 按键扫描+串口屏刷新 | 20ms     | 1 (最低) |
| Cmd_Task | 接收并执行命令      | 阻塞等待 | 2        |
| Q2_Task  | Q2状态机执行        | 10ms     | 2        |
| Q3_Task  | Q3状态机执行        | 10ms     | 2        |
| Q4_Task  | Q4状态机执行        | 10ms     | 2        |

## 通信架构图

```
┌─────────────┐
│  UI_Task    │
│  (按键+显示) │
└──────┬──────┘
       │ xQueueSend (CMD_START_TASK)
       ▼
┌─────────────┐      ┌─────────────┐
│  Cmd_Task   │─────→│  事件组     │
│  (命令处理)  │      │ EVT_START_XX│
└─────────────┘      └──────┬──────┘
                            │ xEventGroupWaitBits
              ┌─────────────┼─────────────┐
              ▼             ▼             ▼
        ┌──────────┐  ┌──────────┐  ┌──────────┐
        │ Q2_Task  │  │ Q3_Task  │  │ Q4_Task  │
        └────┬─────┘  └────┬─────┘  └────┬─────┘
             │             │             │
             ▼             ▼             ▼
        ┌─────────────────────────────────────┐
        │           传感器数据                 │
        │  (互斥量保护 xSensorMutex)          │
        └─────────────────────────────────────┘
             │             │             │
             ▼             ▼             ▼
        ┌─────────────────────────────────────┐
        │         编码器队列                   │
        │  (xEncoderQueue, ISR→Task)          │
        └─────────────────────────────────────┘
```

## 学习要点

### 1. 状态机设计模式

```
状态机 = 状态 + 转换条件 + 动作

switch (state)
{
case STATE_A:
    // 执行动作
    if (条件满足)
    {
        state = STATE_B;  // 切换状态
    }
    break;  // 立即退出
}
```

### 2. 非阻塞 vs 阻塞

| 特性      | 阻塞式 (while)   | 非阻塞式 (switch-case) |
| --------- | ---------------- | ---------------------- |
| 执行时间  | 不确定，可能很久 | 确定，每次<100us       |
| 系统响应  | 卡死             | 正常                   |
| CPU利用率 | 占满             | 按需使用               |
| 适合场景  | 简单轮询         | 多任务实时系统         |

### 3. FreeRTOS任务设计

```c
void vTask(void *pvParameters)
{
    for (;;)
    {
        // 1. 检查事件
        // 2. 执行状态机（非阻塞）
        // 3. 精确等待
        vTaskDelayUntil(&xLastWakeTime, xPeriod);
    }
}
```

### 4. 超时保护设计

```c
typedef struct {
    uint32_t start_time;    // 开始时刻
    uint32_t timeout_ms;    // 超时时限
    bool     enabled;       // 是否启用
} TimeoutWatch;

// 每个状态机都带上超时监视器
if (timeout_is_expired(&sm->timeout))
{
    // 超时处理
}
```

## 与原代码的对比

| 问题         | 原代码       | 重构后       |
| ------------ | ------------ | ------------ |
| while死等    | 有，系统卡死 | 无，非阻塞   |
| Q4复用Q3状态 | 有，逻辑混乱 | 无，独立状态 |
| 超时保护     | 无           | 有           |
| 任务间通信   | 无           | 事件组       |
| 数据封装     | 全局变量     | 结构体       |

## FreeRTOS 通信对象总结

| 通信对象   | 用途         | 本项目使用场景          |
| ---------- | ------------ | ----------------------- |
| EventGroup | 发送简单事件 | 启动/停止任务、超时通知 |
| Queue      | 传递数据     | 编码器数据、UI命令      |
| Mutex      | 保护共享资源 | 传感器数据读写          |
