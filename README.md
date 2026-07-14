# 嵌入式控制架构重构

基于 FreeRTOS 的循迹小车控制架构重构，模块化设计，可移植到任意 MCU。

## 模块说明

| 模块 | 说明 |
|------|------|
| `state_machine_refactor` | 非阻塞状态机 + FreeRTOS 多任务调度 |
| `pid_module` | 位置式/增量式 PID 控制算法 |
| `key_framework_freertos` | 基于队列的按键事件框架 |

## 技术栈

- FreeRTOS（事件组、队列、互斥量）
- C 语言
- 状态机设计模式
