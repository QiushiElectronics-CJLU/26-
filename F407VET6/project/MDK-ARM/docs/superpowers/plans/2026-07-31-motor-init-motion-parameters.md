# Motor Initialization Motion Parameters Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Store acceleration and position-mode speed in every motor object at initialization and use them for default movement commands.

**Architecture:** Extend `Motor_t` with per-motor motion parameters and make `Motor_Init` populate them. The default speed and both position APIs read the saved values; the explicit-acceleration speed API remains a one-command override. Update all `Motor_Init` callers to provide the existing default values.

**Tech Stack:** C11-compatible embedded C, EMM V5 serial protocol, host-side GCC tests.

---

### Task 1: Lock the per-motor command behavior with a host test

**Files:**
- Create: `tests/motor_motion_test.c`
- Test: `tests/motor_motion_test.c`

- [ ] **Step 1: Write the failing test**

```c
Motor_t motor;

Motor_Init(&motor, 1U, 0U, 37U, 600U);
Motor_SetSpeed(&motor, -123);
assert_frame((uint8_t[]){1U, 0xF6U, 1U, 0U, 123U, 37U, 0U, 0x6BU}, 8U);
Motor_SetAbsAngle(&motor, 1.8f);
assert_frame((uint8_t[]){1U, 0xFDU, 0U, 0x02U, 0x58U, 37U, 0U,
                         0U, 1U, 0U, 1U, 0U, 0x6BU}, 13U);
```

Use this complete test structure; `assert_frame` returns an error when the captured frame is different:

```c
typedef struct { uint8_t identifier; } UART_HandleTypeDef;
UART_HandleTypeDef huart3 = {3U};
static uint8_t send_buffer[16];
static uint16_t send_length;
uint16_t Uart_SendData(UART_HandleTypeDef *huart, const uint8_t *buffer, uint16_t length)
{
    (void)huart;
    memcpy(send_buffer, buffer, length);
    send_length = length;
    return length;
}
#define __USART_H__
#include "../Code/Emm_V5.c"
#include "../Code/Motor.c"
static int assert_frame(const uint8_t *expected, uint16_t length)
{
    return (send_length == length && memcmp(send_buffer, expected, length) == 0) ? 0 : 1;
}
```

`main` checks both `assert_frame` results, prints `ok` only when both are zero, and returns `1` otherwise.

- [ ] **Step 2: Run the test to verify it fails**

Run: `gcc -std=c11 -Wall -Wextra -I Code tests/motor_motion_test.c -o tests/motor_motion_test.exe; .\\tests\\motor_motion_test.exe`

Expected: compilation fails because `Motor_Init` still accepts three arguments.

- [ ] **Step 3: Implement the minimal interface and behavior**

In `Code/Motor.h`, add `uint8_t acc` and `uint16_t pos_speed_rpm` to `Motor_t`; change `Motor_Init` to receive `acc` and `pos_speed_rpm`; document their units. In `Code/Motor.c`, initialize both fields, use `motor->acc` in `Motor_SetSpeed`, and use `motor->pos_speed_rpm` plus `motor->acc` in both position command calls. Limit `pos_speed_rpm` to `MOTOR_MAX_RPM` when it is stored. Keep `Motor_SetSpeedWithAcc` as the explicit one-command acceleration override.

```c
motor->acc = acc;
motor->pos_speed_rpm = (pos_speed_rpm > MOTOR_MAX_RPM) ?
                       (uint16_t)MOTOR_MAX_RPM : pos_speed_rpm;
```

- [ ] **Step 4: Run the test to verify it passes**

Run: `gcc -std=c11 -Wall -Wextra -I Code tests/motor_motion_test.c -o tests/motor_motion_test.exe; .\\tests\\motor_motion_test.exe`

Expected: exit code 0 and output `ok`.

### Task 2: Update production initialization call sites

**Files:**
- Modify: `Code/Task.c:269-279`

- [ ] **Step 1: Update every call to provide the existing defaults**

```c
Motor_Init(&motor_all, 0U, 0U, MOTOR_DEFAULT_ACC, MOTOR_DEFAULT_POS_RPM);
Motor_Init(&motor_left, 1U, 0U, MOTOR_DEFAULT_ACC, MOTOR_DEFAULT_POS_RPM);
Motor_Init(&motor_right, 2U, 1U, MOTOR_DEFAULT_ACC, MOTOR_DEFAULT_POS_RPM);
Motor_Init(&motor_pitch, 3U, 1U, MOTOR_DEFAULT_ACC, MOTOR_DEFAULT_POS_RPM);
```

- [ ] **Step 2: Verify no obsolete initializer calls remain**

Run: `rg -n "Motor_Init\\(" Code`

Expected: each result supplies five arguments.

### Task 3: Build and verify the embedded target

**Files:**
- Verify: `project.uvprojx`
- Verify: `tests/motor_motion_test.c`

- [ ] **Step 1: Re-run the host regression test**

Run: `gcc -std=c11 -Wall -Wextra -I Code tests/motor_motion_test.c -o tests/motor_motion_test.exe; .\\tests\\motor_motion_test.exe`

Expected: exit code 0 and output `ok`.

- [ ] **Step 2: Build the Keil project**

Run: `UV4.exe -b project.uvprojx`

Expected: build completes with zero errors.

- [ ] **Step 3: Review the final diff**

Run: `git diff --check; git diff -- Code/Motor.h Code/Motor.c Code/Task.c tests/motor_motion_test.c`

Expected: no whitespace errors; only the planned interface, caller, and regression-test changes are present.
