# FreeRTOS 按键框架

## 文件结构

```
key_framework_freertos/
├── freertos_key.h     # 按键框架头文件
├── freertos_key.c     # 按键框架实现
├── key_example.c      # 使用示例
└── README.md          # 本文件
```

## 架构设计

```
┌─────────────────────────────────────┐
│  硬件层 (hw_key.c)                  │  GPIO 读取
│  key_scan()                         │
└──────────────┬──────────────────────┘
               │ key_read_raw()
┌──────────────▼──────────────────────┐
│  按键扫描任务 (Key_ScanTask)         │  10ms 周期
│  - 消抖处理                         │
│  - 状态机检测                       │
│  - 发送事件到队列                   │
└──────────────┬──────────────────────┘
               │ xQueueSend (KeyEvent_t)
               ▼
┌─────────────────────────────────────┐
│  事件队列 (xKeyQueue)               │  深度 16
│  {KeyID, KeyEvent, tick}            │
└──────────────┬──────────────────────┘
               │ xQueueReceive
       ┌───────┴───────┐
       ▼               ▼
┌──────────┐    ┌──────────┐
│ UI_Task  │    │ Ctrl_Task│    多任务可以
│ 页面切换 │    │ 启动停止 │    同时接收
└──────────┘    └──────────┘
```

## 支持的事件

| 事件                     | 说明     | 时间参数                           |
| ------------------------ | -------- | ---------------------------------- |
| `KEY_EVT_CLICK`        | 单击     | < click_max_ms (200ms)             |
| `KEY_EVT_DOUBLE_CLICK` | 双击     | 间隔 < double_click_gap_ms (300ms) |
| `KEY_EVT_LONG_PRESS`   | 长按     | > long_press_ms (1000ms)           |
| `KEY_EVT_LONG_RELEASE` | 长按松开 | 松开时触发                         |
| `KEY_EVT_REPEAT`       | 连按     | 长按后每 repeat_ms (200ms) 触发    |

## 状态机

```
IDLE ──按下──► PRESSED ──消抖──► DOWN
                          │
              ┌───────────┴───────────┐
              ▼                       ▼
            UP                     LONG_PRESS ──连按──► REPEAT
              │
    ┌─────────┴─────────┐
    ▼                   ▼
  超时→单击         再次按下→DOUBLE_CLICK→双击
```

## API 使用

### 初始化

```c
// 使用默认配置
Key_Init(NULL);

// 自定义配置
KeyConfig config = {
    .active_level = 0,              // 低电平有效
    .debounce_ms = 20,              // 20ms 消抖
    .click_max_ms = 200,            // 200ms 单击上限
    .double_click_gap_ms = 300,     // 300ms 双击间隔
    .long_press_ms = 1000,          // 1000ms 长按
    .repeat_ms = 200,               // 200ms 连按间隔
};
Key_Init(&config);
```

### 按键扫描任务

```c
void vKeyScanTask(void *pvParameters)
{
    Key_Init(NULL);
  
    for (;;)
    {
        Key_ScanTask();  // 周期调用
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(10));
    }
}
```

### 接收按键事件

```c
// 方式1: 非阻塞
KeyEvent_t evt;
if (Key_GetEvent(&evt))
{
    // 处理事件
}

// 方式2: 阻塞等待
KeyEvent_t evt;
if (Key_WaitEvent(&evt, pdMS_TO_TICKS(100)))
{
    // 处理事件
}
```

### 事件处理

```c
switch (evt.event)
{
case KEY_EVT_CLICK:
    // 单击
    break;
case KEY_EVT_DOUBLE_CLICK:
    // 双击
    break;
case KEY_EVT_LONG_PRESS:
    // 长按
    break;
case KEY_EVT_LONG_RELEASE:
    // 长按松开
    break;
case KEY_EVT_REPEAT:
    // 连按
    break;
}
```

## 与原框架的对比

### 对比表

| 特性       | 原框架 (mid_button) | 新框架 (freertos_key) |
| ---------- | ------------------- | --------------------- |
| 消抖       | 依赖时间阈值        | 连续采样确认          |
| 事件传递   | 回调函数            | 队列                  |
| 多任务接收 | 困难                | 天然支持              |
| 丢失事件   | 可能                | 不会                  |
| 代码复杂度 | 较高                | 较低                  |
| 可测试性   | 困难                | 容易                  |

### 原框架的问题

**1. key_scan() 重复调用**

```c
// 原代码：每个按键都调用一次 key_scan()
static uint8_t button_up_read(void)     { return key_scan().up; }
static uint8_t button_left_read(void)   { return key_scan().left; }
// ... 5个按键调用5次，每次读5个GPIO = 25次GPIO读取
```

**2. flex_button_process() 未调用**

```c
// 原代码：定义了但没人调用
static void flex_button_process(void) { ... }
// 实际的事件处理在 flex_button_scan() 中，逻辑混乱
```

**3. 回调函数在中断上下文执行**

```c
// 原代码：回调在 scan 中直接执行
#define EVENT_CB_EXECUTOR(button) if(button->cb) button->cb((flex_button_t*)button)
// 如果回调处理耗时，会阻塞扫描
```

**4. 全局标志位可能丢失**

```c
// 原代码：使用全局标志
uint8_t key_1_flag = 0;
// 如果两次按键间隔太短，第一次会被覆盖
```

### 新框架的改进

**1. GPIO 只读一次**

```c
// 新代码：Key_ScanTask() 中只读一次所有按键
KEY_STATUS status = key_scan();  // 只调用一次
// 然后用 status.up、status.left 等判断
```

**2. 队列传递事件，不丢失**

```c
// 新代码：事件放入队列
KeyEvent_t evt = {KEY_ID_UP, KEY_EVT_CLICK, tick};
xQueueSend(xKeyQueue, &evt, 0);  // 队列满才丢弃
```

**3. 多任务同时接收**

```c
// 新代码：多个任务可以同时从队列读取
// 但每个事件只会被一个任务接收（天然互斥）
if (Key_WaitEvent(&evt, timeout)) { ... }
```

**4. 硬件抽象，易替换**

```c
// 新代码：硬件读取封装在 key_read_raw() 中
static uint8_t key_read_raw(KeyID id) {
    KEY_STATUS status = key_scan();
    // ... 返回对应按键
}
// 换硬件只需改这一个函数
```

## 设计要点

```
原始信号:  __|‾‾|__|‾‾‾‾‾‾‾‾|__|‾‾|__
           ↑   ↑   ↑         ↑   ↑
消抖后:    ____|‾‾‾‾‾‾‾‾‾‾‾‾‾|________
                ↑             ↑
              确认按下       确认松开
```

连续 N 次读取一致才确认状态变化。
