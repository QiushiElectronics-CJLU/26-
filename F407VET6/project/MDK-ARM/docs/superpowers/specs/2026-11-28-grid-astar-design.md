# 10x10 Grid A* Planner Design

## Goal

Implement an isolated A* planner for a 3000 mm by 3000 mm field divided into 300 mm cells. The public result is an ordered array of cell IDs. The planner has one public entry point and does not call PID code, control motors, or connect to the task state machine.

## Cell numbering and configuration

- The field is a 10-column by 10-row grid. Coordinates are in millimeters; X increases right and Y increases down. Valid coordinates are `[0, 3000)` on each axis.
- Cell IDs are row-major and zero-based: `cell_id = y_idx * 10 + x_idx`. The upper-left cell is 0, the upper-right is 9, and the lower-right is 99. Cell centers are `(x_idx * 300 + 150, y_idx * 300 + 150)` mm.
- Obstacle IDs and the two safe-zone approach goal IDs are configured directly in private arrays in `Task/map.c`. The two goal IDs refer to the traversable cells in front of the safe zones. No public cell or goal setter functions are exposed.
- The internal goal array starts with an unconfigured sentinel because the actual field coordinates have not been supplied. A selected goal that remains unconfigured, is outside 0..99, or overlaps an obstacle causes planning to fail without publishing a path.
- The radar coordinate supplies each request's dynamic start cell. If that cell is configured as an obstacle, A* may leave it as the initial node, but may not enter any blocked cell, including the start, later in the route.

## Search and result

- The sole public function is `Map_Plan`. The caller supplies radar X/Y in millimeters, a safe-zone selector, a caller-owned `uint8_t` path array, its capacity, and a path length output.
- Search uses four-connected A* with Manhattan heuristic and fixed-size storage for 100 cells. Diagonal movement and dynamic allocation are excluded.
- The returned array contains row-major cell IDs from the current start cell through the selected goal cell, including both endpoints. The executor can derive cell centers from each ID. The first item has no movement heading; subsequent headings can be derived from adjacent IDs using the project convention: +X is 0 degrees, +Y is 90, -X is 180, and -Y is -90.
- Invalid inputs, invalid internal configuration, blocked/unconfigured goals, unreachable goals, and insufficient output capacity return an error, set the count to zero, and leave the caller's path array unchanged.

## Boundaries

- No `Map_SetCell`, `Map_SetGoal`, PID execution, motor control, or `Task.c` integration.
- The obstacle list and two goal IDs are edited in `map.c` and take effect after rebuilding.
- No path smoothing, diagonal movement, or dynamic obstacle sensing.

## Verification

Host tests build a dedicated test configuration using `MAP_TEST_MODE`. They cover row-major IDs, direct paths, obstacle detours, both goal selectors, blocked-start escape, an isolated region with no route, invalid inputs, buffer capacity, and no partial output on errors. A second build without `MAP_TEST_MODE` verifies that unconfigured production goals are rejected.
