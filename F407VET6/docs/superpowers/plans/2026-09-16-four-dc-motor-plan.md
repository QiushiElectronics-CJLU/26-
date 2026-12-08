# F407 四路直流电机替换实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在不修改 `Task.c/.h` 的前提下，将 F407 工程的 EMM-V5 步进电机控制替换为四路本地 PWM + AB 相编码器速度控制，并同步 CubeMX 配置。

**Architecture:** `Motor.c/.h` 保留任务层现有 API，内部使用固定四路硬件资源表、双通道 PWM、定时器编码器和速度 PID。TIM1/2/3/4 作为编码器，TIM8/9/10/11/12 作为 PWM，TIM6 产生 1 ms 系统任务节拍；`My_Timer.c` 在 TIM6 回调中先更新四路电机，再转发原有 `Task_Timer`。

**Tech Stack:** STM32F407 HAL、CubeMX `.ioc`、Keil MDK-ARM 工程、主机侧 GCC 测试。

---

### Task 1: 建立四路硬件映射回归测试

**Files:**
- Create: `F407VET6/project/MDK-ARM/tests/motor_mapping_test.c`
- Test target: `F407VET6/project/MDK-ARM/Code/Motor.h`

- [ ] **Step 1: Write the failing test**

创建主机侧测试，验证四个编号可取得预期 PWM/编码器资源标识，并验证目标速度限幅。测试通过 `Motor_GetHardwareMap()` 获取只读映射，不依赖 HAL 寄存器：

```c
#include <stdint.h>
#include <stdio.h>
#include "../Code/Motor.h"

static int expect_u8(uint8_t actual, uint8_t expected, const char *name)
{
    if (actual != expected) {
        printf("%s: %u != %u\n", name, actual, expected);
        return 1;
    }
    return 0;
}

int main(void)
{
    const Motor_HardwareMap_t *map;
    int failures = 0;

    map = Motor_GetHardwareMap(1U);
    failures += expect_u8(map->pwm_a_id, MOTOR_PWM_TIM10_CH1, "m1 pwm a");
    failures += expect_u8(map->pwm_b_id, MOTOR_PWM_TIM11_CH1, "m1 pwm b");
    failures += expect_u8(map->encoder_id, MOTOR_ENCODER_TIM4, "m1 encoder");
    map = Motor_GetHardwareMap(2U);
    failures += expect_u8(map->pwm_a_id, MOTOR_PWM_TIM12_CH1, "m2 pwm a");
    failures += expect_u8(map->pwm_b_id, MOTOR_PWM_TIM12_CH2, "m2 pwm b");
    failures += expect_u8(map->encoder_id, MOTOR_ENCODER_TIM3, "m2 encoder");
    map = Motor_GetHardwareMap(3U);
    failures += expect_u8(map->pwm_a_id, MOTOR_PWM_TIM9_CH1, "m3 pwm a");
    failures += expect_u8(map->pwm_b_id, MOTOR_PWM_TIM9_CH2, "m3 pwm b");
    failures += expect_u8(map->encoder_id, MOTOR_ENCODER_TIM2, "m3 encoder");
    map = Motor_GetHardwareMap(4U);
    failures += expect_u8(map->pwm_a_id, MOTOR_PWM_TIM8_CH3, "m4 pwm a");
    failures += expect_u8(map->pwm_b_id, MOTOR_PWM_TIM8_CH4, "m4 pwm b");
    failures += expect_u8(map->encoder_id, MOTOR_ENCODER_TIM1, "m4 encoder");
    failures += expect_u8(Motor_LimitTargetRpm(6000), MOTOR_MAX_RPM, "rpm high");
    failures += expect_u8(Motor_LimitTargetRpm(-6000), (uint8_t)MOTOR_MAX_RPM, "rpm low magnitude");
    printf(failures == 0 ? "ok\n" : "fail\n");
    return failures != 0;
}
```

- [ ] **Step 2: Run test to verify it fails**

Run from `F407VET6/project/MDK-ARM`:

```powershell
gcc -I../Drivers/STM32F4xx_HAL_Driver/Inc -I../Drivers/CMSIS/Device/ST/STM32F4xx/Include -I../Drivers/CMSIS/Include -ICode tests/motor_mapping_test.c -o tests/motor_mapping_test.exe
```

Expected: compile failure because `Motor_HardwareMap_t`, mapping constants, `Motor_GetHardwareMap`, `Motor_LimitTargetRpm`, and the new `MOTOR_MAX_RPM` contract do not exist in the current EMM-V5 header.

### Task 2: Replace Motor interface and implementation

**Files:**
- Modify: `F407VET6/project/MDK-ARM/Code/Motor.h`
- Modify: `F407VET6/project/MDK-ARM/Code/Motor.c`
- Delete: `F407VET6/project/MDK-ARM/Code/Emm_V5.h`
- Delete: `F407VET6/project/MDK-ARM/Code/Emm_V5.c`

- [ ] **Step 1: Define the compatibility interface**

`Motor.h` defines `MOTOR_COUNT=4`, `MOTOR_MAX_RPM=1000`, mapping enum values, `Motor_HardwareMap_t`, a `Motor_t` containing address/id, direction, PID state, target and feedback fields, and preserves these declarations used by `Task.c`: `Motor_Init`, `Motor_Enable`, `Motor_Disable`, `Motor_Stop`, `Motor_SetZero`, `Motor_SetSpeed`, `Motor_SetSpeedWithAcc`, `Motor_SetAbsAngle`, `Motor_SetRelAngle`, `Motor_MultiSetSpeed`, `Motor_MultiSetRelAngle`, `Motor_MultiSetAbsAngle`, `Motor_ProcessByte`, `Motor_CompareLastValue`. Add `Motor_GetHardwareMap`, `Motor_LimitTargetRpm`, and `Motor_ControlAll_1ms`.

- [ ] **Step 2: Implement the hardware resource table**

In `Motor.c`, bind motor IDs 0..3 to the approved timers/channels and GPIO pin comments. Resolve timer handles from `tim.h` (`htim1`, `htim2`, `htim3`, `htim4`, `htim6`, `htim8`, `htim9`, `htim10`, `htim11`, `htim12`). `Motor_Init` maps Task's IDs 0..3, initializes target/feedback/PID state, starts both PWM channels and the encoder timer once.

- [ ] **Step 3: Implement PWM and encoder control**

Use signed PWM: positive drives PWM A and clears PWM B; negative clears PWM A and drives PWM B; zero clears both. Read each encoder as a signed 16-bit counter delta, accumulate position, calculate RPM using elapsed milliseconds, apply low-pass filtering, and run bounded PI/PID output using a 1 ms control callback. `Motor_SetSpeed` stores a signed, limited target and resets integral/derivative state; multi-speed calls update every supplied object. Position APIs remain local compatibility helpers and must not call EMM-V5 or UART3.

- [ ] **Step 4: Run the mapping test**

Compile the test with a minimal HAL stub or the project headers after the implementation. Expected output: `ok` and exit code 0.

### Task 3: Reconfigure generated timer and GPIO support

**Files:**
- Modify: `F407VET6/project/Core/Inc/tim.h`
- Modify: `F407VET6/project/Core/Src/tim.c`
- Modify: `F407VET6/project/Core/Src/gpio.c`
- Modify: `F407VET6/project/Core/Inc/main.h` only if generated pin labels must be removed

- [ ] **Step 1: Add timer handles and prototypes**

Declare and initialize TIM1, TIM2, TIM3, TIM4, TIM8, TIM9, TIM10, TIM11, TIM12 as encoder/PWM timers and TIM6 as a 1 ms base timer. Use 1 MHz timer counters (`Prescaler=168-1` for APB2 timers and `84-1` for APB1 timers), PWM ARR `1000-1`, encoder ARR `65535`, and TIM6 period `1000-1` for 1 ms.

- [ ] **Step 2: Configure GPIO alternate functions in MSP init**

Configure these pins with the F407 alternate functions:

```text
PB8 AF3 TIM10_CH1, PB9 AF3 TIM11_CH1
PB14 AF9 TIM12_CH1, PB15 AF9 TIM12_CH2
PE5 AF3 TIM9_CH1, PE6 AF3 TIM9_CH2
PC8 AF3 TIM8_CH3, PC9 AF3 TIM8_CH4
PD12/PD13 AF2 TIM4_CH1/CH2
PA6/PA7 AF2 TIM3_CH1/CH2
PA5/PB3 AF1 TIM2_CH1/CH2
PE9/PE11 AF1 TIM1_CH1/CH2
```

No motor direction GPIOs are added because each A4950 input is a PWM leg.

- [ ] **Step 3: Add TIM6 interrupt and preserve existing task timing**

Enable `TIM6_DAC_IRQn`, implement `TIM6_DAC_IRQHandler` in `stm32f4xx_it.c`, and change `My_Timer.c` to dispatch on TIM6. The callback calls `Motor_ControlAll_1ms()` before `Task_Timer()`.

- [ ] **Step 4: Run a static configuration check**

Use `rg` to confirm all 16 motor pins, all nine timer instances, and TIM6 interrupt appear in the generated source and header files. Expected: every mapping appears exactly in the intended timer MSP block.

### Task 4: Synchronize CubeMX and Keil project metadata

**Files:**
- Modify: `F407VET6/project/project.ioc`
- Modify: `F407VET6/project/MDK-ARM/project.uvprojx`
- Modify: `F407VET6/project/Core/Src/main.c`

- [ ] **Step 1: Update `.ioc` peripheral and pin declarations**

Add TIM2/3/6/8/9/10/11/12 and encoder/PWM signal assignments for all listed pins. Remove TIM4 PWM and replace it with encoder mode. Keep UART declarations and the existing buzzer. Set TIM6 as the only periodic task interrupt and TIM1 as encoder mode.

- [ ] **Step 2: Update `main.c` initialization order**

Call all new `MX_TIMx_Init()` functions before `Task_Init()`. Start `HAL_TIM_Base_Start_IT(&htim6)` instead of TIM1. Keep UART and Task initialization unchanged; do not edit `Task.c/.h`.

- [ ] **Step 3: Remove obsolete project file entries**

Delete `Emm_V5.c/.h` entries from the `Code` group and confirm no source or header in the project includes `Emm_V5.h`.

- [ ] **Step 4: Verify project references**

Run:

```powershell
rg -n "Emm_V5|TIM6|TIM12|TIM10|TIM11|TIM9|TIM8|TIM3|TIM2|PB8|PB9|PB14|PB15|PE5|PE6|PC8|PC9|PD12|PD13|PA6|PA7|PB3|PA5|PE9|PE11" project
```

Expected: no `Emm_V5` project/source reference; all timer and pin assignments present in `.ioc`, HAL source, and project metadata.

### Task 5: Build and regression verification

**Files:**
- Test: `F407VET6/project/MDK-ARM/tests/motor_mapping_test.c`
- Build target: `F407VET6/project/MDK-ARM/project.uvprojx`

- [ ] **Step 1: Run host tests**

Run the new mapping test and unaffected parser/PID tests that do not depend on EMM-V5. Expected: all selected tests exit 0.

- [ ] **Step 2: Run Keil build**

Run the approved Keil build command for `project.uvprojx`. Expected: exit code 0 with no undefined `Emm_V5` symbols and no duplicate timer handles.

- [ ] **Step 3: Inspect final diff and status**

Run `git diff --check` and `git status --short`. Confirm `Task.c/.h` have no changes, the four PWM/encoder mappings are present, and only intended generated/configuration files changed.

- [ ] **Step 4: Commit implementation**

```powershell
git add project/Core project/MDK-ARM/Code project/MDK-ARM/Task/Task.c project/MDK-ARM/Task/Task.h project/MDK-ARM/project.uvprojx project/project.ioc docs/superpowers/plans/2026-09-16-four-dc-motor-plan.md
git commit -m "feat: replace f407 motor control with four dc motors"
```
