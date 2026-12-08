# Task_FindHome state 3 设计

## 目标

补全 `Task_FindHome()` 的 state 3：小车转到安全区模式指定的绝对航向，并持续记录安全区位于图像中心的左侧或右侧，供后续状态使用。

## 状态与数据

- 新增全局 `safe_zone_side_flag`：`1` 表示左侧，`2` 表示右侧。
- state 2 保持现有的安全区接近控制。
- state 3 每个任务周期依据最新 `target_x` 更新 `safe_zone_side_flag`：小于 `CAM_SAFETY_X1` 记录为左侧，否则记录为右侧。
- `mode_safe_angle == 1` 的航向目标为 `-90` 度；`mode_safe_angle == 2` 的航向目标为 `+90` 度。

## 运动控制

state 3 比较当前 `angle` 与目标航向。误差在容差外时仅发出对应的左转或右转命令；进入容差后清除前进与旋转命令，并下发一次停止。state 3 保持完成状态，不再沿用转向期间的电机输出。

## 验证

新增主机侧测试，覆盖两种模式的目标角度、转向方向、到位停止，以及两侧 `safe_zone_side_flag` 的更新。
