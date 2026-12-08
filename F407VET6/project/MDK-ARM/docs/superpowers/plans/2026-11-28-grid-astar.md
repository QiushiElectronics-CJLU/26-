# Numbered 10x10 Grid A* Planner Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Implement a stand-alone A* planner for a 3000 mm square field split into 10 by 10 cells, with private numbered obstacle/goal configuration and an output path of row-major cell IDs.

**Architecture:** `Task/map.c` owns the obstacle-ID list, two goal IDs, map initialization, and bounded four-neighbor A* search. `Task/map.h` exposes one public function, `Map_Plan`, which accepts radar coordinates and returns a caller-owned `uint8_t` array of cell IDs. There is no configuration setter, PID, motor, or task-state dependency.

**Tech Stack:** Embedded C99, Keil MDK project, host GCC regression executable.

---

### Task 1: Define the numbered path API and failing tests

**Files:**
- Modify: `project/MDK-ARM/Task/map.h`
- Modify: `project/MDK-ARM/tests/nav_path_test.c`

- [x] Define public geometry and goal selector macros: `MAP_ROWS=10U`, `MAP_COLS=10U`, `MAP_CELL_SIZE_MM=300U`, `MAP_CELL_COUNT=100U`, and goal selectors A=0U and B=1U. Add Chinese comments to all public macros and types.
- [x] Expose only `Map_Plan(uint16_t radar_x_mm, uint16_t radar_y_mm, uint8_t goal_id, uint8_t *path_cell_ids, uint8_t path_capacity, uint8_t *path_count)` and `Map_Result_t`; remove cell/waypoint types and setter declarations.
- [x] Document row-major IDs (`id = y_idx * 10 + x_idx`), field coordinate bounds, cell center formula, inclusion of start and goal, blocked-start escape, and error output behavior.
- [x] Replace old executor tests with tests that call `Map_Plan`, use `MAP_TEST_MODE` test-only obstacle/goal data, check numbered paths and failure behavior, and verify production sentinel goals are rejected without the test macro.
- [x] Verify the new tests fail against the previous API with `gcc -DMAP_TEST_MODE -std=c99 -Wall -Wextra -Werror -Wconversion -Wshadow project/MDK-ARM/tests/nav_path_test.c project/MDK-ARM/Task/map.c -o nav_path_test.exe`.

### Task 2: Implement private numbered map configuration and A*

**Files:**
- Modify: `project/MDK-ARM/Task/map.c`
- Modify: `project/MDK-ARM/tests/nav_path_test.c`

- [x] Add private obstacle-ID and two-goal-ID arrays in `map.c`. Use a sentinel for unconfigured production values; test constants are enabled only by `MAP_TEST_MODE`.
- [x] Build a private 100-cell blocked map on each planning call. Reject obstacle IDs outside 0..99 and reject the selected goal if it is unconfigured, out of range, or blocked.
- [x] Convert valid radar coordinates to row-major start ID; reject coordinates >=3000 mm. Permit a blocked start only as the initial node; reject blocked neighbors during every expansion.
- [x] Implement four-connected A* with Manhattan heuristic, deterministic neighbor order `+X, +Y, -X, -Y`, a fixed 100-node indexed min-heap, and no dynamic allocation.
- [x] Reconstruct into a private reverse buffer; copy IDs to the caller only after route and capacity validation. Set count to zero on failure and preserve the caller buffer.
- [x] Test direct paths, obstacle detours, both selectable goals, row-major numbering, blocked-start escape, isolated no-route cases, invalid coordinates/goal selectors/pointers, insufficient capacity, and production unconfigured-goal rejection.
- [x] Add UTF-8 module comments and complete Chinese Doxygen fields for every function definition; keep private data, macros, and functions ordered as required.

### Task 3: Register only the planner and verify isolation

**Files:**
- Modify: `project/MDK-ARM/project.uvprojx`
- Verify: `project/MDK-ARM/Task/Task.c`
- Verify: `project/MDK-ARM/tests/nav_path_test.c`

- [x] Keep `Task/map.c` and `Task/map.h` registered in Keil's `Task` group; remove stale `nav_executor.c/.h` entries.
- [x] Parse `project.uvprojx` with PowerShell XML APIs and verify exactly one map source and header entry and no executor entry.
- [x] Search `Task.c` for planner API references and the map module for PID/motor references; verify both searches return no matches.
- [x] Compile and run the test configuration with `gcc -DMAP_TEST_MODE -std=c99 -Wall -Wextra -Werror -Wconversion -Wshadow project/MDK-ARM/tests/nav_path_test.c project/MDK-ARM/Task/map.c -o nav_path_test.exe`; expected output: `numbered grid A* planner tests passed`.
- [x] Compile and run without `MAP_TEST_MODE`; expected output: `production map configuration guard passed`.
- [x] Verify UTF-8 comments, public prefixes, static private data/functions, and remove generated test executables.
