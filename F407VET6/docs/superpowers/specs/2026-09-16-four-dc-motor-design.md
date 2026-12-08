# F407 四路直流电机替换设计

## 目标

在不修改 `Task.c/.h` 的前提下，移除 F407 当前基于 EMM-V5 串口步进驱动的电机实现，改为四路本地 PWM + AB 相编码器控制，并保留任务层正在使用的 `Motor_t`、`Motor_Init`、`Motor_SetSpeed` 和 `Motor_MultiSetSpeed` 接口。

## 引脚与定时器

| 电机 | PWM A/B | PWM 定时器 | 编码器 A/B | 编码器定时器 |
| --- | --- | --- | --- | --- |
| 1 | PB8/PB9 | TIM10_CH1/TIM11_CH1 | PD12/PD13 | TIM4_CH1/CH2 |
| 2 | PB14/PB15 | TIM12_CH1/CH2 | PA6/PA7 | TIM3_CH1/CH2 |
| 3 | PE5/PE6 | TIM9_CH1/CH2 | A5/B3 | TIM2_CH1/CH2 |
| 4 | PC8/PC9 | TIM8_CH3/CH4 | PE9/PE11 | TIM1_CH1/CH2 |

TIM6 取代 TIM1 作为 1 ms 任务节拍。TIM1 保留给 4 号电机编码器。PD12/PD13 原有舵机功能暂不保留，Task 文件不修改。

## 软件结构

- `Motor.c/.h`：四路电机资源表、PWM 输出、编码器计数、速度 PID、任务层兼容接口。
- `My_Timer.c`：TIM6 周期回调中调用电机 1 ms 控制，再调用原有 `Task_Timer`。
- `tim.c/.h`、`gpio.c`、`project.ioc`：同步配置定时器、GPIO、复用功能和中断。
- `project.uvprojx`：移除 `Emm_V5.c/.h` 工程引用；保留其余任务和串口文件。

## 控制行为

`Motor_SetSpeed` 接收带符号目标 RPM；正负号决定方向，PWM 由速度 PID 计算。`Motor_MultiSetSpeed` 逐路更新目标并立即执行一次输出。零速度清除 PID 状态并关闭 PWM。位置和 EMM-V5 协议接口保留为兼容入口，但不再发送串口协议。

## 验证

主机侧测试检查四路硬件资源映射和目标速度限幅；静态检查确保 CubeMX 配置包含全部定时器、引脚和 TIM6 中断，工程文件不再引用 EMM-V5。
