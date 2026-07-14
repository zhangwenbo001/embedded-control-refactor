# PID 控制模块

## 文件结构

```
pid_module/
├── pid.h                 # 位置式PID头文件
├── pid.c                 # 位置式PID实现
├── pid_incremental.h     # 增量式PID头文件
├── pid_incremental.c     # 增量式PID实现
└── main.c                # 演示程序
```

## 两种 PID 对比

| 特性 | 位置式 PID | 增量式 PID |
|------|-----------|-----------|
| 输出 | 绝对值 u(k) | 增量 Δu(k) |
| 积分 | 累加误差，需抗饱和 | 天然抗饱和 |
| 适用 | 位置、角度控制 | 速度、电机控制 |
| 公式 | `u = Kp·e + Ki·Σe + Kd·Δe` | `Δu = Kp·Δe + Ki·e + Kd·Δ²e` |

## 位置式 PID 优化

- 梯形积分：`(e(k)+e(k-1))/2` 累加，比矩形积分更精确
- 积分分离：偏差过大时停止积分，防止超调
- 积分衰减：偏差过大时主动衰减 10%
- 角度环绕：`PID_Calc_Angle()` 处理 0°/360° 边界

## API 使用

```c
// 位置式 PID
PID pid;
PID_Init(&pid, 10, 0.5, 2, 500, 1000, -1000);  // kp, ki, kd, iLimit, outMax, outMin
PID_SetTarget(&pid, 100);
float out = PID_Calc(&pid, feedback);

// 增量式 PID
PID_Inc pid;
PID_Inc_Init(&pid, 8, 0.3, 1, 500, -500);
PID_Inc_SetTarget(&pid, 100);
float out = PID_Inc_Calc(&pid, feedback);
```

## 运行演示

```bash
gcc main.c pid.c pid_incremental.c -o pid_demo && ./pid_demo
```
