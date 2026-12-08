# 循迹线性补偿恢复设计

## 目标

移除反比例补偿函数逻辑，恢复直线循迹的线性单侧补偿。

## 范围

- 仅修改 `Code/Line.c`；`Code/Line.h` 和测试文件保持不变。
- 保留基础速度 90、基础降速 20、左右轮方向和最终速度限幅。

## 计算规则

```text
now = |line_location|
line_speed_dif = LINE_SPEED_DIFFERENCE × now / LINE_POSITION_MAX_ABS
```

`LINE_SPEED_DIFFERENCE` 设为 50，居中补偿为 0，最外侧单侧补偿为 50。删除 `Line_CalculateSpeedDifference()`、反比例系数宏和独立反比例上限宏。

## 验证

使用直接包含真实 `Code/Line.c` 的轻量 GCC 测试验证偏移 `0、1、3、5、7` 的补偿为 `0、7、21、35、50`；不运行完整 Keil 构建。
