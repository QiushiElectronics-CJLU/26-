# 二抓剩余目标与墙距脱离实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 普通首次抓取只确认一块黑色或绿色后，先沿安全区墙面法线脱离至距墙超过 500 mm，再从未抓取的黑绿一至三号目标中选最近目标进行二抓。

**Architecture:** 抓取状态与私有墙距常量留在 `Task.c`。目标坐标继续经相机模块现有原子 `Take` 接口读取，二抓候选逐一读取黑绿一至三号并排除首次抓取的颜色和编号。雷达坐标换算为车体中心后计算到对应场地边界的距离，并把场地法线方向转换为底盘 X/Y 命令。

**Tech Stack:** STM32F407 C99 固件，Keil MDK 工程，GCC 主机状态机回归，PowerShell 测试提取脚本。

---

### Task 1: 先补齐二抓行为回归

**Files:**
- Modify: `project/MDK-ARM/tests/task_double_grab_test.c`
- Modify: `project/MDK-ARM/tests/task_double_grab_test.ps1`
- Test: `project/MDK-ARM/tests/task_double_grab_test.ps1`

- [ ] **Step 1: 为编号目标和雷达增加可控测试输入**

扩展测试替身，使黑、绿一至三号分别有独立坐标和新数据标志，雷达也有可控坐标、新数据标志。将 `Cam_Black3_Take`、`Cam_Green3_Take` 与 `Cam_Radar_Take` 映射到测试替身，并让提取脚本包含 `Task_RadarPositionValid` 和 `Task_RadarToCenter`。

- [ ] **Step 2: 添加剩余目标和墙距状态断言**

增加独立场景，分别验证黑一后只可选黑二、黑三、绿一、绿二、绿三，绿一后只可选黑一、黑二、黑三、绿二、绿三。增加上墙、下墙的 500 mm 边界与雷达缺帧断言。

- [ ] **Step 3: 运行回归并确认预期失败**

运行：`powershell -NoProfile -ExecutionPolicy Bypass -File project/MDK-ARM/tests/task_double_grab_test.ps1`

预期：编译成功，因当前任务分发器无法调用黑三/绿三或现有逻辑没有墙距准备阶段而在新断言处失败。

### Task 2: 实现墙距脱离与剩余编号搜索

**Files:**
- Modify: `project/MDK-ARM/Task/Task.c`
- Test: `project/MDK-ARM/tests/task_double_grab_test.c`

- [ ] **Step 1: 扩展私有目标读取分发**

在 `Task_TargetTake` 中按目标编号分发黑、绿一至三号。二抓选候选时跳过首次抓取的准确颜色和编号，并为其他五个候选各自保存完整坐标后按最大 `y` 选择。

目标分发应保持现有函数签名，并增加明确的三号分支。

```c
case 2U:
    if (target_idx == 3U) return Cam_Black3_Take(position);
    if (target_idx == 2U) return Cam_Black2_Take(position);
    return Cam_Black1_Take(position);
case 3U:
    if (target_idx == 3U) return Cam_Green3_Take(position);
    if (target_idx == 2U) return Cam_Green2_Take(position);
    return Cam_Green1_Take(position);
```

- [ ] **Step 2: 保存首次抓取编号并进入墙距准备状态**

首次验爪恰好一黑或一绿时，将当前 `task_target_idx` 与颜色一同记录。计数清零后进入二抓准备状态，橙色抓取和首次绿色专用搬运保持现有分支。

- [ ] **Step 4: 实现墙距闭环状态**

私有状态消费有效雷达坐标，调用 `Task_RadarPositionValid` 与 `Task_RadarToCenter`。上墙距离使用车体中心 `y`，下墙距离使用 `TASK_FIELD_SIZE_MM - y`。距离不大于 `500.0f` 时，按 `angle` 将朝场地内部的地图 Y 方向转换为车体 X/Y 速度，沿用现有安全区横移速度 `SPEED_X302`。有效距离超过阈值时发出停车命令并进入搜索状态。

地图法向转换使用车体航向，保持 `Task_Motor_Flag` 的 X 轴向右、Y 轴向前约定。

```c
const float map_y_speed = (mode_safe_angle == 1U) ? SPEED_X302 : -SPEED_X302;
const float angle_rad = angle * (PI / 180.0f);
const float move_x = map_y_speed * cosf(angle_rad);
const float move_y = map_y_speed * sinf(angle_rad);
Task_Motor_Flag(move_x, move_y, 0.0f);
```

- [ ] **Step 5: 运行二抓回归确认通过**

运行：`powershell -NoProfile -ExecutionPolicy Bypass -File project/MDK-ARM/tests/task_double_grab_test.ps1`

预期：输出 `PASS`，覆盖黑一后余下五个目标、绿一后余下五个目标、墙距边界、二抓接近、验爪、重试和满圈回家。

### Task 3: 检查相机接口和固件集成

**Files:**
- Verify: `project/MDK-ARM/Code/Cam.h`
- Verify: `project/MDK-ARM/Code/Cam.c`
- Verify: `project/MDK-ARM/project.uvprojx`

- [ ] **Step 1: 确认六个编号接口均已由当前 Keil 工程编译**

检查 `Cam.h` 声明、`Cam.c` 定义和 `project.uvprojx` 源文件引用。现有工程应已实现六个接口，本任务不修改相机模块。

- [ ] **Step 2: 执行现有抓取与安全区回归**

运行：`powershell -NoProfile -ExecutionPolicy Bypass -File project/MDK-ARM/tests/task_double_grab_test.ps1`、`powershell -NoProfile -ExecutionPolicy Bypass -File project/MDK-ARM/tests/task_home_judge_test.ps1`、`powershell -NoProfile -ExecutionPolicy Bypass -File project/MDK-ARM/tests/task_nearest_search_test.ps1`。

预期：三项回归均输出 `PASS`。
