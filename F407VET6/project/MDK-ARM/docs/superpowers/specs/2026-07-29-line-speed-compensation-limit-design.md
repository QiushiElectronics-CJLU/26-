# 循迹补偿系数与上限分离设计

## 目标

将反比例速度补偿的曲线系数和最大单侧补偿量拆为两个独立宏，便于分别调节转向强度和输出上限。

## 范围

- 源码仅修改 `Code/Line.c`；`Code/Line.h` 不增加接口。
- 不修改基础速度、基础降速、左右轮方向、速度限幅或测试文件。

## 宏与计算规则

```c
#define LINE_SPEED_DIFFERENCE_COEFFICIENT (30)
#define LINE_SPEED_DIFFERENCE_MAX         (25)
```

对非零绝对偏移 `x`，先计算 `raw = coefficient / (LINE_POSITION_MAX_ABS + 1 - x)`，再返回 `min(raw, LINE_SPEED_DIFFERENCE_MAX)`；`x` 为零时返回零。

默认参数下，偏移 `1、3、5、7` 分别得到 `4、6、10、25`。系数增大时内侧补偿随之增强，最大补偿量始终由独立上限宏约束。

## 验证

使用直接包含真实 `Code/Line.c` 的轻量主机测试，核对上述四组结果和上限生效；不运行完整 Keil 构建。
