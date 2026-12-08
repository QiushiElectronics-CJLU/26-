# Grid Path Executor Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add an isolated executor that follows `Map_Plan` cell IDs, drives the three existing PID objects, and reports running, arrived, or error without connecting to `Task.c`.

**Architecture:** Implement a stateless-per-frame `NavExecutor_Update` in a new `.c/.h` pair. It validates the supplied route and pose, selects the next cell center and cardinal heading, updates public radar and angle PID objects, then converts map-frame PID outputs into body-frame velocity. Host tests link the real `PID_Update` and replace only the three PID globals.

**Tech Stack:** C99, STM32 Keil uVision project XML, GCC host tests.

---

### Task 1: Define the test contract

**Files:**
- Create: `project/MDK-ARM/tests/nav_executor_test.c`
- Test: `project/MDK-ARM/Code/PID.c`
- Test: `project/MDK-ARM/Task/nav_executor.c`

- [x] Write host tests for a two-cell route: cell 1 targets cell 2 center `(750, 150)`, entering cell 2 returns `ARRIVED` only when all three configured PID deadzones pass in that same call.
- [x] Write tests for intermediate-cell advancement, skipped frames choosing the furthest route cell, and one-cell routes.
- [x] Write tests asserting headings for east/west/south/north are respectively `0/180/90/-90`, and measured yaw wrapping chooses the nearest equivalent angle.
- [x] Write tests for body-frame conversion at yaw 0 and 90 degrees, plus zeroed outputs on invalid pointers, invalid IDs, non-adjacent route cells, and out-of-map coordinates.
- [x] Compile the test against the not-yet-created executor and confirm the expected missing-symbol failure.

### Task 2: Implement the isolated executor module

**Files:**
- Create: `project/MDK-ARM/Task/nav_executor.h`
- Create: `project/MDK-ARM/Task/nav_executor.c`
- Modify: `project/MDK-ARM/tests/nav_executor_test.c`

- [x] Define prefixed result and command types and the single public `NavExecutor_Update` API. Use caller-owned route/count/pose inputs and command output.
- [x] Validate route length `1..100`, IDs `0..99`, four-neighbor adjacency, finite yaw, bounded coordinates, and all pointers before touching PID state; zero command on every error.
- [x] Convert radar coordinates to row-major cell IDs, select the following route cell (or furthest matched cell after a skipped frame), and target its center in millimeters.
- [x] Select only cardinal angle targets from the next path segment; at the final cell use the incoming segment, and use zero degrees for a one-cell route. Wrap measured yaw to the equivalent nearest that target.
- [x] Reset PID integral/error/derivative/previous-measurement/output state only when that controller's target changes, then call `PID_Update` once on each of the three PID objects.
- [x] Convert map X/Y outputs with the approved sine/cosine rotation and negate angle output for W. Return arrived only at the final route cell when all three PIDs pass `PID_IsWithinDeadzone` in this update.
- [x] Run strict C99 host compilation and the executor test; refine only against failing cases.

### Task 3: Expose PID globals and register the module

**Files:**
- Modify: `project/MDK-ARM/Code/pid_data.h`
- Modify: `project/MDK-ARM/Code/pid_data.c`
- Modify: `project/MDK-ARM/project.uvprojx`

- [x] Declare `PID_radar_x` and `PID_radar_y` in `pid_data.h`; leave their existing zero initialization and all PID tuning unchanged.
- [x] Add `nav_executor.c` and `nav_executor.h` to the existing Keil `Task` group, preserving valid project XML.
- [x] Compile and run the host test using fake PID globals and the project's real `PID.c`.

### Task 4: Verify boundaries and project integration

**Files:**
- Verify: `project/MDK-ARM/Task/nav_executor.c`
- Verify: `project/MDK-ARM/Task/nav_executor.h`
- Verify: `project/MDK-ARM/Task/Task.c`
- Verify: `project/MDK-ARM/project.uvprojx`

- [x] Run executor and existing map planner host tests with strict warnings enabled.
- [x] Parse `project.uvprojx` as XML and confirm both executor files are registered once.
- [x] Confirm `Task.c` contains no executor include or call, and inspect module declarations/comments against `AGENTS.md` conventions.
- [ ] Remove only test executables created during verification and report exact commands and results.
