# Bluetooth Emergency Stop Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make the Bluetooth `stop` command latch a highest-priority motor stop until a manual movement command arrives.

**Architecture:** Add one task-module emergency-stop flag. The Bluetooth command handler sets or clears it; the motor task checks it before direction flags so automatic state-machine writes cannot energize a motor while stopped.

**Tech Stack:** STM32 HAL, C, Keil MDK host test executable.

---

### Task 1: Verify the regression in a host test

**Files:**
- Create: `project/MDK-ARM/tests/task_emergency_stop_test.c`
- Test: `project/MDK-ARM/tests/task_emergency_stop_test.exe`

- [ ] **Step 1: Write the failing test**

Create a host test that stubs `dianji()`, preloads a moving direction, invokes the Bluetooth `key,stop` path, then simulates a later automatic direction update and invokes `Task_Motor()`. Assert that all three captured motor speeds are zero. Add a second assertion that `key,forward` releases the latch and produces the existing forward speeds.

- [ ] **Step 2: Run the test to verify it fails**

Run: `project/MDK-ARM/tests/task_emergency_stop_test.exe`

Expected: failure because the current implementation has no persistent emergency-stop state and a later motor task can apply the automatic direction.

### Task 2: Latch motor emergency stop in the task module

**Files:**
- Modify: `project/MDK-ARM/Task/Task.c`
- Modify: `project/MDK-ARM/Task/Task.h`
- Test: `project/MDK-ARM/tests/task_emergency_stop_test.exe`

- [ ] **Step 1: Add a module-scoped emergency-stop flag**

In `Task.c`, define a `uint8_t` emergency-stop flag with the other motor state. Keep it private to the module; no public API is needed because command parsing is in the same module.

- [ ] **Step 2: Make `stop` immediately de-energize and latch**

In the `key,stop` branch, set the latch, clear both direction flags, and directly call `dianji(MOTOE_1, 0)`, `dianji(MOTOE_2, 0)`, and `dianji(MOTOE_3, 0)` so the active movement stops during that receive cycle.

- [ ] **Step 3: Block all later motor dispatch while latched**

At the beginning of `Task_Motor()`, before its pending-task early return and direction checks, check the latch. While set, output zero speed to all three motors and return. This gives the latch priority over automatic motion scheduling.

- [ ] **Step 4: Release only for manual movement commands**

In each existing Bluetooth branch for `forward`, `back`, `zuo`, `you`, `left`, and `right`, clear the latch before setting the direction flags. Do not clear it in `start`, servo, camera, yaw-zero, slider, timer, sensor, or automatic-task code.

- [ ] **Step 5: Add Chinese UTF-8 documentation**

Update the `Task.c` function comment and each changed logical block with Chinese UTF-8 comments. Update `Task.h` declarations only if a public declaration becomes necessary; otherwise retain its existing interface.

- [ ] **Step 6: Run the regression test to verify it passes**

Run: `project/MDK-ARM/tests/task_emergency_stop_test.exe`

Expected: exit code 0; the three speeds remain zero after an automatic motion request, and a later manual forward command releases the stop.

### Task 3: Build firmware and inspect scope

**Files:**
- Modify: `project/MDK-ARM/Task/Task.c`
- Modify: `project/MDK-ARM/Task/Task.h`

- [ ] **Step 1: Build the Keil target**

Run: `D:\\Academy\\Keil\\UV4\\UV4.exe -b project\\MDK-ARM\\project.uvprojx -j0`

Expected: build reports zero errors.

- [ ] **Step 2: Inspect the final diff**

Run: `git diff -- project/MDK-ARM/Task/Task.c project/MDK-ARM/Task/Task.h`

Expected: only the emergency-stop latch, immediate zero-speed writes, manual-command release logic, and Chinese comments appear.
