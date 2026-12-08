# 电机初始化运动参数设计

## 目标

为每个 `Motor_t` 对象保存加速度和位置模式速度，使初始化后的速度与位置命令使用该对象的参数。

## 接口

`Motor_Init` 调整为：

```c
void Motor_Init(Motor_t *motor,
                uint8_t addr,
                uint8_t dir_reverse,
                uint8_t acc,
                uint16_t pos_speed_rpm);
```

其中 `acc` 为驱动协议原始加速度值（0~255），`pos_speed_rpm` 为位置模式速度。

## 数据与行为

在 `Motor_t` 中增加 `acc` 和 `pos_speed_rpm` 两个字段。初始化时写入这两个字段。

- `Motor_SetSpeed` 作为默认速度接口，调用 `Motor_SetSpeedWithAcc` 并使用 `motor->acc`。
- `Motor_SetSpeedWithAcc` 保留为单次速度命令覆盖加速度的接口，不修改电机对象保存的默认加速度。
- `Motor_SetAbsAngle` 与 `Motor_SetRelAngle` 发送位置命令时使用 `motor->pos_speed_rpm` 和 `motor->acc`。

## 边界与验证

现有速度符号、方向反转和 RPM 限幅逻辑保持不变。位置速度的协议范围与现有速度上限一致，将在初始化时限幅。测试将覆盖初始化参数保存、默认速度加速度传递和位置命令参数传递。
