# Grid Path Executor Design

## Goal

Add an isolated executor that follows the numbered cell path returned by `Map_Plan`. It updates the radar X/Y and angle PID instances and returns body-frame velocity commands and a running/arrived/error result. It does not call `Task_Motor_Flag` or connect to `Task.c`.

## Inputs and path progression

- The executor receives the path ID array and count, current radar X/Y coordinates in millimeters, current yaw in degrees, and a command output structure.
- IDs use the planner's row-major numbering: `id = y_idx * 10 + x_idx`. The path includes its start and destination cells, and each adjacent pair must be four-connected.
- Each update maps the current radar coordinate to a cell ID and finds it in the path. If it matches an intermediate path cell, the next path ID becomes the target; if a radar frame skipped ahead to a later path cell, progression follows the furthest matching cell. A current cell outside the path is an error and returns zero velocity.
- PID X/Y targets are the center of the selected target cell: `x = (id % 10) * 300 + 150`, `y = (id / 10) * 300 + 150`. A cell is considered entered when the radar coordinate maps to its ID, without waiting for its center.

## PID and heading behavior

- `PID_radar_x`, `PID_radar_y`, and `PID_angle` are the controllers updated once per call. The radar PID declarations are added to `pid_data.h`; their existing zero initialization and gains remain unchanged for the user to configure later.
- When a cell-center or cardinal angle target changes, clear that PID's integral, error history, derivative state, and previous measurement so history from the old target does not carry into the new segment.
- For a non-final target, the angle target is the direction from the current path cell toward the next target cell. At the final cell, use the direction of the incoming final segment. A one-cell path uses 0 degrees. Valid targets are only 0, 90, -90, and 180 degrees.
- Wrap the measured yaw to the equivalent angle nearest the cardinal target before calling `PID_Update`, keeping the PID target itself on a cardinal angle. Convert map-frame PID outputs using `body_x = -map_x * sin(yaw) + map_y * cos(yaw)` and `body_y = map_x * cos(yaw) + map_y * sin(yaw)`. Return W as the negative angle PID output, matching `Task_TurnToAngle`'s motor sign convention.
- Intermediate cells advance immediately on cell entry. Only at the final cell does the executor require X, Y, and angle PIDs all to be within their configured deadzones in the same update call before returning `ARRIVED`.
- The executor does not configure PID gains, limits, or deadzones. With the current zero-initialized radar PID objects, outputs remain zero and arrival cannot be reported until the user configures them.

## API and boundaries

- Add one `nav_executor.c/.h` module with a public `NavExecutor_Update` function, prefixed result/command types, and private validation, cell conversion, heading, angle-wrap, and PID-reset helpers.
- Reject null pointers, empty or oversized paths, out-of-field coordinates, invalid IDs, and non-adjacent path cells. On error, zero the command output.
- Do not read CAM state, IMU globals, or motors directly. The later caller supplies a complete pose frame and decides when to consume it.
- Keep the executor disconnected from `Task.c`; register the module in Keil for independent buildability.

## Verification

Host tests use configurable fake PID globals and the project's real `PID_Update` implementation. Cover path validation, cell-center targets, intermediate advancement, skipped path frames, all four cardinal headings, angle wrap, body-frame conversion, final-cell three-PID arrival, zero-output error handling, and the fact that `Task.c` has no executor call.
