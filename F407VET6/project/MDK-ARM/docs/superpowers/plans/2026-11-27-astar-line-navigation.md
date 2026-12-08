# A* Line Navigation Implementation Plan

> **For agentic workers:** Implement the steps in order and keep each module independently testable.

**Goal:** Add an A* map planner that returns one collision-safe straight segment and a separate executor that converts live pose error into body-frame X/Y/W commands.

**Architecture:** `Task/map.c/.h` owns the 3 m field, four independently configurable obstacle rectangles, footprint inflation, and bounded A* search. `Task/nav_executor.c/.h` follows one supplied segment using live absolute position and yaw, returning a body-frame command without calling or modifying `Task.c`.

**Tech Stack:** C99, STM32F407 project, host GCC tests.

---

### Task 1: Testable planner and executor contracts

**Files:**
- Create: `project/MDK-ARM/tests/nav_path_test.c`
- Create: `project/MDK-ARM/Task/map.h`
- Create: `project/MDK-ARM/Task/nav_executor.h`

- [x] Define public coordinate, obstacle, segment, pose, configuration, command, and result types.
- [x] Add tests for default obstacle parameters, per-obstacle updates, footprint clearance, valid next-segment planning, and executor body-frame output.
- [x] Compile and run the test before implementation; it failed because the module implementations did not exist.

### Task 2: A* map planner

**Files:**
- Create: `project/MDK-ARM/Task/map.c`
- Modify: `project/MDK-ARM/Task/map.h`
- Modify: `project/MDK-ARM/tests/nav_path_test.c`

- [x] Configure four 150 mm by 100 mm rectangles from the drawing as individually editable defaults at approximately `(1175,900)`, `(1825,900)`, `(1175,2100)`, and `(1825,2100)` mm, using the field top-left as origin.
- [x] Inflate obstacles and shrink field bounds by the vehicle circumscribed radius plus clearance; validate every segment sample against the same free-space predicate.
- [x] Run bounded 4-connected A* with an indexed binary heap and return the farthest clear endpoint on the first route segment, capped by the caller's requested segment length.
- [x] Add tests for detouring around obstacles, goal projection into the vehicle-clearance boundary near the safe zone, invalid configurations, and no-route handling.

### Task 3: Straight-segment executor

**Files:**
- Create: `project/MDK-ARM/Task/nav_executor.c`
- Modify: `project/MDK-ARM/Task/nav_executor.h`
- Modify: `project/MDK-ARM/tests/nav_path_test.c`

- [x] Compute along-track and cross-track errors from live pose and the supplied segment.
- [x] Convert field-frame correction into vehicle body X/Y using yaw; calculate bounded W correction toward the segment heading using the task's existing turn sign convention.
- [x] Stop with an arrived result inside the configured endpoint tolerance; reject invalid inputs and zero/degenerate segments.
- [x] Test forward motion, lateral correction, yaw wrap, output limiting, arrival stop, and invalid inputs.

### Task 4: Project registration and verification

**Files:**
- Modify: `project/MDK-ARM/project.uvprojx`
- Delete: `project/Core/Inc/map.h` (the previous incorrect public module is no longer used)

- [x] Register both new source/header pairs in the Keil Task group without adding calls to `Task.c`.
- [x] Run the host navigation test with `gcc -std=c99 -Wall -Wextra -Werror -Wconversion -Wshadow` and `-lm`.
- [x] Parse `project.uvprojx`, verify `Task.c` has no navigation calls, and confirm the previous root map header is absent.
- [x] Attempt the existing yaw regression script; it cannot compile because it references the missing legacy `Code/HWT101.c` module.
