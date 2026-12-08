/* M370 软件默认参数；按实际机构修改本文件对应的头文件宏。 */
#include "motor_m370_data.h"
#include "X_V2.h"
#include <float.h>

const MotorM370_Config_t MotorM370_DefaultConfig =
{
    MOTOR_M370_DEFAULT_ADDR,        // 默认电机地址，范围 1～255
    MOTOR_M370_DEFAULT_REVERSE,     // 默认安装方向，0 为正常，1 为反转
    MOTOR_M370_DEFAULT_TORQUE_RAMP, // 默认力矩电流斜率，单位 mA/s，0 为直接给定
    MOTOR_M370_DEFAULT_ACC,         // 默认加速加速度，单位 RPM/s，0 为直接给定速度
    MOTOR_M370_DEFAULT_DEC,         // 默认减速加速度，单位 RPM/s，0 为不使用减速斜坡
    MOTOR_M370_DEFAULT_POS_RPM,     // 默认位置模式最大速度，单位 RPM
    MOTOR_M370_DEFAULT_SYNC         // 默认同步标志，0 为立即执行，1 为等待同步触发
};

/* 编号一的电机，地址一，使用软件默认运动参数。 */
MotorM370_t motor_m370_1 =
{
    {
        2U, 1u, MOTOR_M370_DEFAULT_TORQUE_RAMP,
        MOTOR_M370_DEFAULT_ACC, MOTOR_M370_DEFAULT_DEC,
        MOTOR_M370_DEFAULT_POS_RPM, MOTOR_M370_DEFAULT_SYNC
    },
    MOTOR_M370_MODE_STOP, 0, 0.0f, 0.0f
};

/* 编号二的电机，地址二，使用软件默认运动参数。 */
MotorM370_t motor_m370_2 =
{
    {
        1U, 1u, MOTOR_M370_DEFAULT_TORQUE_RAMP,
        MOTOR_M370_DEFAULT_ACC, MOTOR_M370_DEFAULT_DEC,
        MOTOR_M370_DEFAULT_POS_RPM, MOTOR_M370_DEFAULT_SYNC
    },
    MOTOR_M370_MODE_STOP, 0, 0.0f, 0.0f
};

/* 编号三的电机，地址三，使用软件默认运动参数。 */
MotorM370_t motor_m370_3 =
{
    {
        3U, 1u, MOTOR_M370_DEFAULT_TORQUE_RAMP,
        MOTOR_M370_DEFAULT_ACC, MOTOR_M370_DEFAULT_DEC,
        MOTOR_M370_DEFAULT_POS_RPM, MOTOR_M370_DEFAULT_SYNC
    },
    MOTOR_M370_MODE_STOP, 0, 0.0f, 0.0f
};

/**
 * @brief 将三个电机的速度命令打包为一帧广播多电机命令发送
 * @param speed_1_rpm 编号一电机的带符号速度，单位 RPM
 * @param speed_2_rpm 编号二电机的带符号速度，单位 RPM
 * @param speed_3_rpm 编号三电机的带符号速度，单位 RPM
 * @return 一表示整帧串口发送成功，零表示参数无效、组帧缓存占用或发送失败
 */
uint8_t MotorM370_SetSpeeds(float speed_1_rpm, float speed_2_rpm, float speed_3_rpm)
{
    MotorM370_t *motors[3] = {&motor_m370_1, &motor_m370_2, &motor_m370_3};
    float speeds[3] = {speed_1_rpm, speed_2_rpm, speed_3_rpm};
    float magnitudes[3];
    float targets[3];
    uint8_t directions[3];
    uint8_t index;

    /* 避免覆盖外部尚未发送的多电机命令；本接口须在主循环中串行调用。 */
    if (MMCL_count != 0U)
    {
        return 0U;
    }

    /* 校验整批参数，拒绝非有限速度、广播地址及无效安装方向。 */
    for (index = 0U; index < 3U; index++)
    {
        if (!(speeds[index] >= -FLT_MAX && speeds[index] <= FLT_MAX) ||
            (motors[index]->config.addr == 0U) ||
            (motors[index]->config.dir_reverse > 1U))
        {
            return 0U;
        }
    }
    if ((motors[0]->config.addr == motors[1]->config.addr) ||
        (motors[0]->config.addr == motors[2]->config.addr) ||
        (motors[1]->config.addr == motors[2]->config.addr))
    {
        return 0U;
    }

    /* 限制速度范围，修正方向，并计算协议零点一 RPM 分辨率的缓存目标。 */
    for (index = 0U; index < 3U; index++)
    {
        magnitudes[index] = speeds[index] < 0.0f ? -speeds[index] : speeds[index];
        if (magnitudes[index] > MOTOR_M370_MAX_RPM)
        {
            magnitudes[index] = MOTOR_M370_MAX_RPM;
        }
        directions[index] = (uint8_t)((speeds[index] < 0.0f ? 1U : 0U) ^
                                      motors[index]->config.dir_reverse);
        targets[index] = (float)(uint16_t)(magnitudes[index] * 10.0f) / 10.0f;
        if (speeds[index] < 0.0f)
        {
            targets[index] = -targets[index];
        }
    }

    /* 每条速度子命令九字节，使用各电机加速度，批量命令无需额外同步触发。 */
    for (index = 0U; index < 3U; index++)
    {
        X_V2_MMCL_Vel_Control(motors[index]->config.addr, directions[index],
                              motors[index]->config.acc, magnitudes[index], false);
    }

    /* 广播帧为 00 AA 00 20、三条完整速度命令及 6B，共三十二字节。 */
    X_V2_Multi_Motor_Cmd(0U);
    if (X_V2_GetLastSendResult() == 0U)
    {
        return 0U;
    }

    /* 整帧发送成功后统一更新三个对象，发送成功不代表电机已经执行。 */
    for (index = 0U; index < 3U; index++)
    {
        motors[index]->mode = MOTOR_M370_MODE_SPEED;
        motors[index]->target_current_ma = 0;
        motors[index]->target_speed_rpm = targets[index];
        motors[index]->target_angle_deg = 0.0f;
    }
    return 1U;
}

/**
 * @brief 一帧发送三台电机的速度命令，并为每台电机设置相同的最大电流
 * @param speed_1_rpm 编号一电机的带符号速度，单位 RPM
 * @param speed_2_rpm 编号二电机的带符号速度，单位 RPM
 * @param speed_3_rpm 编号三电机的带符号速度，单位 RPM
 * @param max_current_ma 每台电机的电流上限，单位 mA，超过三千时限幅到三千
 * @return 一表示整帧串口发送成功，零表示参数无效、组帧缓存占用或发送失败
 */
uint8_t MotorM370_SetSpeedsWithCurrentLimit(float speed_1_rpm, float speed_2_rpm,
                                           float speed_3_rpm, uint16_t max_current_ma)
{
    MotorM370_t *motors[3] = {&motor_m370_1, &motor_m370_2, &motor_m370_3};
    float speeds[3] = {speed_1_rpm, speed_2_rpm, speed_3_rpm};
    float magnitude;
    float targets[3];
    uint16_t velocities[3];
    uint8_t directions[3];
    uint8_t index;

    /* 保留外部尚未发送的多电机命令；本接口须在主循环中串行调用。 */
    if (MMCL_count != 0U)
    {
        return 0U;
    }

    /* 校验全部速度与电机配置，失败时不装载任何子命令。 */
    for (index = 0U; index < 3U; index++)
    {
        if (!(speeds[index] >= -FLT_MAX && speeds[index] <= FLT_MAX) ||
            (motors[index]->config.addr == 0U) ||
            (motors[index]->config.dir_reverse > 1U))
        {
            return 0U;
        }
    }
    if ((motors[0]->config.addr == motors[1]->config.addr) ||
        (motors[0]->config.addr == motors[2]->config.addr) ||
        (motors[1]->config.addr == motors[2]->config.addr))
    {
        return 0U;
    }

    /* 按硬件规格限制每台电机的最大电流，不将其作为恒定电流目标。 */
    if (max_current_ma > MOTOR_M370_MAX_CURRENT_MA)
    {
        max_current_ma = MOTOR_M370_MAX_CURRENT_MA;
    }

    /* 速度限幅并量化到零点一 RPM，结合安装方向计算协议方向。 */
    for (index = 0U; index < 3U; index++)
    {
        magnitude = speeds[index] < 0.0f ? -speeds[index] : speeds[index];
        if (magnitude > MOTOR_M370_MAX_RPM)
        {
            magnitude = MOTOR_M370_MAX_RPM;
        }
        velocities[index] = (uint16_t)(magnitude * 10.0f);
        targets[index] = (float)velocities[index] / 10.0f;
        if (speeds[index] < 0.0f)
        {
            targets[index] = -targets[index];
        }
        directions[index] = (uint8_t)((speeds[index] < 0.0f ? 1U : 0U) ^
                                      motors[index]->config.dir_reverse);
    }

    /* 按手册装载十一字节的 C6 子命令，使用各电机加速度，忽略单机同步标志。 */
    for (index = 0U; index < 3U; index++)
    {
        MMCL_cmd[MMCL_count++] = motors[index]->config.addr;
        MMCL_cmd[MMCL_count++] = 0xC6U;
        MMCL_cmd[MMCL_count++] = directions[index];
        MMCL_cmd[MMCL_count++] = (uint8_t)(motors[index]->config.acc >> 8);
        MMCL_cmd[MMCL_count++] = (uint8_t)motors[index]->config.acc;
        MMCL_cmd[MMCL_count++] = (uint8_t)(velocities[index] >> 8);
        MMCL_cmd[MMCL_count++] = (uint8_t)velocities[index];
        MMCL_cmd[MMCL_count++] = 0U;
        MMCL_cmd[MMCL_count++] = (uint8_t)(max_current_ma >> 8);
        MMCL_cmd[MMCL_count++] = (uint8_t)max_current_ma;
        MMCL_cmd[MMCL_count++] = 0x6BU;
    }

    /* 三条子命令合为三十八字节广播帧，一次发送，无需额外同步触发。 */
    X_V2_Multi_Motor_Cmd(0U);
    if (X_V2_GetLastSendResult() == 0U)
    {
        return 0U;
    }

    /* 仅发送成功后记录速度目标；电流上限不写入力矩目标或实际反馈。 */
    for (index = 0U; index < 3U; index++)
    {
        motors[index]->mode = MOTOR_M370_MODE_SPEED;
        motors[index]->target_current_ma = 0;
        motors[index]->target_speed_rpm = targets[index];
        motors[index]->target_angle_deg = 0.0f;
    }
    return 1U;
}

/**
 * @brief 将三个电机的力矩命令打包为一帧广播发送，不额外限制转速
 * @param current_1_ma 编号一电机的带符号力矩电流，单位 mA
 * @param current_2_ma 编号二电机的带符号力矩电流，单位 mA
 * @param current_3_ma 编号三电机的带符号力矩电流，单位 mA
 * @return 一表示整帧串口发送成功，零表示配置无效、组帧缓存占用或发送失败
 */
uint8_t MotorM370_SetTorques(int16_t current_1_ma, int16_t current_2_ma, int16_t current_3_ma)
{
    MotorM370_t *motors[3] = {&motor_m370_1, &motor_m370_2, &motor_m370_3};
    int32_t currents[3] = {current_1_ma, current_2_ma, current_3_ma};
    uint16_t magnitudes[3];
    uint8_t directions[3];
    uint8_t index;

    /* 保留外部尚未发送的多电机命令；本接口须在主循环中串行调用。 */
    if (MMCL_count != 0U)
    {
        return 0U;
    }

    /* 校验整批地址和安装方向，配置无效时不装载任何子命令。 */
    for (index = 0U; index < 3U; index++)
    {
        if ((motors[index]->config.addr == 0U) ||
            (motors[index]->config.dir_reverse > 1U))
        {
            return 0U;
        }
    }
    if ((motors[0]->config.addr == motors[1]->config.addr) ||
        (motors[0]->config.addr == motors[2]->config.addr) ||
        (motors[1]->config.addr == motors[2]->config.addr))
    {
        return 0U;
    }

    /* 在宽整数中限制电流并取绝对值，避免最小负数取反溢出，按安装方向修正符号。 */
    for (index = 0U; index < 3U; index++)
    {
        if (currents[index] > MOTOR_M370_MAX_CURRENT_MA)
        {
            currents[index] = MOTOR_M370_MAX_CURRENT_MA;
        }
        if (currents[index] < -MOTOR_M370_MAX_CURRENT_MA)
        {
            currents[index] = -MOTOR_M370_MAX_CURRENT_MA;
        }
        magnitudes[index] = (uint16_t)(currents[index] < 0 ? -currents[index] : currents[index]);
        directions[index] = (uint8_t)((currents[index] < 0 ? 1U : 0U) ^
                                      motors[index]->config.dir_reverse);
    }

    /* 使用各电机的电流斜率装载三条力矩命令，批量命令忽略单机同步标志。 */
    for (index = 0U; index < 3U; index++)
    {
        X_V2_MMCL_Torque_Control(motors[index]->config.addr, directions[index],
                                 motors[index]->config.torque_ramp, magnitudes[index], false);
    }

    /* 广播帧共三十二字节，一次发送后由各电机执行，无需额外同步触发。 */
    X_V2_Multi_Motor_Cmd(0U);
    if (X_V2_GetLastSendResult() == 0U)
    {
        return 0U;
    }

    /* 发送成功后统一记录限幅后的目标电流，记录值不代表电机实际反馈。 */
    for (index = 0U; index < 3U; index++)
    {
        motors[index]->mode = MOTOR_M370_MODE_TORQUE;
        motors[index]->target_current_ma = (int16_t)currents[index];
        motors[index]->target_speed_rpm = 0.0f;
        motors[index]->target_angle_deg = 0.0f;
    }
    return 1U;
}
