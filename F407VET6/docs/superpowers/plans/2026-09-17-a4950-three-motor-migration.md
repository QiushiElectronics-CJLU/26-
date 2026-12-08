# A4950 Three-Motor Migration Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 将 F407 工程完整迁移到三路 A4950 双 PWM 电机驱动，并在 main 中初始化和测试电机1。

**Architecture:** A4950 驱动内部维护三路固定硬件资源表，分别绑定 TIM12/TIM3、TIM9/TIM2、TIM8/TIM1。Task 只通过 A4950 公共接口设置三路目标速度，TIM5 每 1 ms 调用 A4950 全部电机速度控制。

**Tech Stack:** STM32F407 HAL、ARMCC5、Keil MDK、主机 GCC 测试。

---

### Task 1: 配置 A4950 三路硬件

**Files:**
- Modify: `project/MDK-ARM/Code/A4950.c`
- Modify: `project/MDK-ARM/Code/A4950.h`
- Test: `project/MDK-ARM/tests/a4950_mapping_test.c`

- [ ] 写入三路资源表：TIM12_CH1/CH2+TIM3、TIM9_CH1/CH2+TIM2、TIM8_CH3/CH4+TIM1。
- [ ] 保持 PWM 范围 0～1000，正值 IN1 PWM/IN2 低，负值相反。
- [ ] 增加只读硬件映射接口，供主机测试验证。
- [ ] 运行主机映射和 PWM 输出测试，预期输出 `ok`。

### Task 2: 迁移 Task 到 A4950

**Files:**
- Modify: `project/MDK-ARM/Task/Task.c`
- Modify: `project/MDK-ARM/Task/Task.h`

- [ ] 用 `A4950_SetSpeedRpm(1..3, speed)` 替换旧多电机速度接口。
- [ ] 用 `A4950_Stop(A4950_MOTOR_ALL)` 替换旧停止接口。
- [ ] 删除旧 Motor 对象初始化，保留舵机初始化和任务算法。

### Task 3: 迁移 TIM5 调度

**Files:**
- Modify: `project/MDK-ARM/Code/My_Timer.c`
- Modify: `project/MDK-ARM/Code/My_Timer.h`

- [ ] TIM5 回调调用 `A4950_SpeedControlTask(A4950_MOTOR_ALL)`。
- [ ] 保持随后调用 `Task_Timer()`。
- [ ] 更新回调测试并验证仅 TIM5 触发一次控制和任务分发。

### Task 4: main 初始化与工程引用

**Files:**
- Modify: `project/Core/Src/main.c`
- Modify: `project/MDK-ARM/project.uvprojx`
- Modify: `project/MDK-ARM/Code/My_Uart_Rx.c`
- Modify: `project/MDK-ARM/Code/My_Uart_Rx.h`

- [ ] main 包含 A4950 头文件，在所有 TIM 初始化后调用 `A4950_Init()`。
- [ ] main 使用 `A4950_SetPwm(1U, 200)` 测试电机1。
- [ ] 删除无用途的旧 Motor 头文件引用。
- [ ] Keil 工程用 A4950.c/.h 替换缺失的 Motor.c/.h。

### Task 5: 完整验证

**Files:**
- Verify: `project/project.ioc`
- Verify: `project/MDK-ARM/project/project.build_log.htm`

- [ ] 搜索活动源码，确认不存在旧 `Motor_` API 和缺失的 `Motor.h` 引用。
- [ ] 运行全部相关主机测试。
- [ ] 执行 Keil 全量构建，要求 0 Error(s)。
- [ ] 对比 `.ioc` 哈希，确认 CubeMX 配置未修改。
