# Find Home State 3 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Complete `Task_FindHome()` state 3 so the vehicle turns to the mode-selected absolute yaw, stops on arrival, and continuously records the safety zone side.

**Architecture:** Add one exported side flag and one yaw-tolerance macro to the task module. State 3 derives the target yaw from `mode_safe_angle`, records the latest `target_x` side every task cycle, and uses yaw error to issue a single turn direction or a stop command.

**Tech Stack:** C, STM32 HAL project, existing host-side C test harness.

---

### Task 1: Add a failing state-3 host test

**Files:**
- Create: `C:\Users\Chen\Desktop\CUETCAC\F407VET6\project\MDK-ARM\tests\task_find_home_state3_test.c`

- [ ] **Step 1: Write the failing test**

Create a host harness matching `task_emergency_stop_test.c`: stub motor, UART, servo, camera, and HWT101 interfaces; include `../Task/Task.c` after defining `__TASK_H`. Drive the state machine from states 0 and 1 into state 2, set `target_x = 400`, `target_y = 100`, and call `Task_FindHome()` ten times so it reaches state 3. Assert these cases:

```c
mode_safe_angle = 1U;
angle = 0.0f;
target_x = 399U;
Task_FindHome();
Task_Motor();
assert_spin_left();
assert(safe_zone_side_flag == 1U);

angle = -90.0f;
target_x = 401U;
Task_FindHome();
Task_Motor();
assert_all_motors_stopped();
assert(safe_zone_side_flag == 2U);

mode_safe_angle = 2U;
angle = 0.0f;
Task_FindHome();
Task_Motor();
assert_spin_right();
```

- [ ] **Step 2: Run the test to verify it fails**

Run:

```powershell
gcc -std=c99 -Wall -Wextra project/MDK-ARM/tests/task_find_home_state3_test.c -o project/MDK-ARM/tests/task_find_home_state3_test.exe
& project/MDK-ARM/tests/task_find_home_state3_test.exe
```

Expected: compilation failure because `safe_zone_side_flag` and state-3 motor behavior do not yet exist.

### Task 2: Implement state 3 and its public side flag

**Files:**
- Modify: `C:\Users\Chen\Desktop\CUETCAC\F407VET6\project\MDK-ARM\Task\Task.c:41-62,242-329`
- Modify: `C:\Users\Chen\Desktop\CUETCAC\F407VET6\project\MDK-ARM\Task\Task.h:16-29`

- [ ] **Step 1: Add module state and public declaration**

In `Task.c`, add the Chinese-commented definitions:

```c
// 安全区相对图像中心的位置：1 为左侧，2 为右侧
uint8_t safe_zone_side_flag;

// 回家转向的航向角允许误差，单位为度
#define CAM_ANGLE_ERROE 10
```

In `Task.h`, add the declaration beside task interfaces:

```c
// 获取安全区最后一次位于图像中心的左侧或右侧。
extern uint8_t safe_zone_side_flag;
```

- [ ] **Step 2: Implement the state-3 control branch**

Replace the empty state 3 with this behavior, retaining Chinese function-section comments:

```c
case 3:
    /* 实时记录安全区相对图像中心的位置。 */
    if (target_x < CAM_SAFETY_X1)
        safe_zone_side_flag = 1U;
    else
        safe_zone_side_flag = 2U;

    /* 根据安全区模式选择回家目标航向。 */
    if (mode_safe_angle == 1U)
        target_angle = -90.0f;
    else
        target_angle = 90.0f;

    /* 当前航向高于目标时左转以减小航向角；低于目标时右转。 */
    task_motor_flag = 1U;
    dir_march_flag = 0U;
    if (angle > (target_angle + CAM_ANGLE_ERROE))
        dir_spin_flag = 1U;
    else if (angle < (target_angle - CAM_ANGLE_ERROE))
        dir_spin_flag = 2U;
    else
        dir_spin_flag = 0U;
    break;
```

Declare `float target_angle;` at the top of `Task_FindHome()`. This logic maps mode 1 to -90°, mode 2 to +90°, records the side in both modes, and clears both motion axes when within ±10°.

- [ ] **Step 3: Run the test to verify it passes**

Run the same compile and execution commands from Task 1.

Expected: process exits with code 0 and prints `ok`.

- [ ] **Step 4: Build the embedded target**

Run the established Keil batch build for the project.

Expected: `Task.c` and `Task.h` compile without warnings or errors.

- [ ] **Step 5: Review the exact diff**

Run:

```powershell
git diff --check -- project/MDK-ARM/Task/Task.c project/MDK-ARM/Task/Task.h project/MDK-ARM/tests/task_find_home_state3_test.c
git diff -- project/MDK-ARM/Task/Task.c project/MDK-ARM/Task/Task.h project/MDK-ARM/tests/task_find_home_state3_test.c
```

Expected: only the state-3 implementation, its declared side flag, and its focused test are changed.

- [ ] **Step 6: Commit the completed change**

```powershell
git add project/MDK-ARM/Task/Task.c project/MDK-ARM/Task/Task.h project/MDK-ARM/tests/task_find_home_state3_test.c docs/superpowers/plans/2026-10-03-find-home-state3.md
git commit -m "feat: complete find home turn state"
```
