/* M370 电机对象及运动接口；协议组帧交由 X_V2，串口发送交由 My_Uart。 */
#include "motor_m370.h"
#include "X_V2.h"
#include <float.h>
#include <stddef.h>

/**
 * @brief 判断浮点参数是否为有限数
 * @param value 待检查参数
 * @return 有限数返回一，否则返回零
 */
static uint8_t MotorM370_IsFinite(float value)
{
    /* 利用比较同时排除非数值及正负无穷。 */
    return ((value >= -FLT_MAX) && (value <= FLT_MAX)) ? 1U : 0U;
}

/**
 * @brief 检查电机配置是否有效
 * @param config 电机配置
 * @return 有效返回一，否则返回零
 */
static uint8_t MotorM370_ConfigValid(const MotorM370_Config_t *config)
{
    /* 排除广播地址、非法标志与无法用于位置运动的速度。 */
    return ((config != NULL) && (config->addr != 0U) &&
            (config->dir_reverse <= 1U) && (config->sync <= 1U) &&
            (config->pos_speed_rpm >= 0.1f) &&
            (config->pos_speed_rpm <= MOTOR_M370_MAX_RPM)) ? 1U : 0U;
}

/**
 * @brief 检查对象及对象配置
 * @param motor 电机对象
 * @return 有效返回一，否则返回零
 */
static uint8_t MotorM370_Valid(const MotorM370_t *motor)
{
    /* 空对象不访问配置，调用前必须先初始化对象。 */
    return ((motor != NULL) && MotorM370_ConfigValid(&motor->config)) ? 1U : 0U;
}

/**
 * @brief 根据控制量符号与安装方向获取协议方向
 * @param motor 电机对象
 * @param value 带符号控制量
 * @return 零为顺时针，一为逆时针
 */
static uint8_t MotorM370_Direction(const MotorM370_t *motor, float value)
{
    /* 正负号决定原始方向，再按安装方向修正。 */
    return (uint8_t)((value < 0.0f ? 1U : 0U) ^ motor->config.dir_reverse);
}

/**
 * @brief 成功发送后记录目标状态
 * @param motor 电机对象
 * @param mode 命令模式
 * @param current 力矩电流目标
 * @param speed 速度目标
 * @param angle 角度目标或增量
 * @return 发送成功为一，否则为零
 */
static uint8_t MotorM370_Record(MotorM370_t *motor, MotorM370_Mode_t mode,
                                int16_t current, float speed, float angle)
{
    /* 发送失败时保留最近一次成功发送的目标。 */
    if (X_V2_GetLastSendResult() == 0U)
    {
        return 0U;
    }

    /* 保存指令目标，不将其解释为电机实际反馈。 */
    motor->mode = mode;
    motor->target_current_ma = current;
    motor->target_speed_rpm = speed;
    motor->target_angle_deg = angle;
    return 1U;
}

/**
 * @brief 使用软件默认参数初始化电机对象
 * @param motor 电机对象
 * @param addr 电机地址，一到二百五十五
 * @param dir_reverse 安装方向，零正常，一反转
 * @return 初始化成功为一，参数无效为零
 */
uint8_t MotorM370_Init(MotorM370_t *motor, uint8_t addr, uint8_t dir_reverse)
{
    MotorM370_Config_t config = MotorM370_DefaultConfig;

    /* 默认运动参数保持独立，覆盖本电机的地址与安装方向。 */
    config.addr = addr;
    config.dir_reverse = dir_reverse;
    return MotorM370_InitWithConfig(motor, &config);
}

/**
 * @brief 使用自定义配置初始化对象，不发送串口命令
 * @param motor 电机对象
 * @param config 默认运动参数
 * @return 初始化成功为一，参数无效为零
 */
uint8_t MotorM370_InitWithConfig(MotorM370_t *motor, const MotorM370_Config_t *config)
{
    /* 检查全部配置，失败时保留原对象内容。 */
    if ((motor == NULL) || !MotorM370_ConfigValid(config))
    {
        return 0U;
    }

    /* 保存配置并清空软件目标，使能需另行调用。 */
    motor->config = *config;
    motor->mode = MOTOR_M370_MODE_STOP;
    motor->target_current_ma = 0;
    motor->target_speed_rpm = 0.0f;
    motor->target_angle_deg = 0.0f;
    return 1U;
}

/**
 * @brief 立即使能电机
 * @param motor 电机对象
 * @return 发送成功为一，否则为零
 */
uint8_t MotorM370_Enable(MotorM370_t *motor)
{
    /* 校验电机对象。 */
    if (!MotorM370_Valid(motor))
    {
        return 0U;
    }

    /* 使能命令立即执行，不等待同步触发。 */
    X_V2_En_Control(motor->config.addr, true, false);
    return X_V2_GetLastSendResult();
}

/**
 * @brief 立即失能电机并清空软件目标
 * @param motor 电机对象
 * @return 发送成功为一，否则为零
 */
uint8_t MotorM370_Disable(MotorM370_t *motor)
{
    /* 校验电机对象。 */
    if (!MotorM370_Valid(motor))
    {
        return 0U;
    }

    /* 立即失能，发送成功后记录停止状态。 */
    X_V2_En_Control(motor->config.addr, false, false);
    return MotorM370_Record(motor, MOTOR_M370_MODE_STOP, 0, 0.0f, 0.0f);
}

/**
 * @brief 立即停止电机
 * @param motor 电机对象
 * @return 发送成功为一，否则为零
 */
uint8_t MotorM370_Stop(MotorM370_t *motor)
{
    /* 校验电机对象。 */
    if (!MotorM370_Valid(motor))
    {
        return 0U;
    }

    /* 停止始终立即执行，成功后清空软件目标。 */
    X_V2_Stop_Now(motor->config.addr, false);
    return MotorM370_Record(motor, MOTOR_M370_MODE_STOP, 0, 0.0f, 0.0f);
}

/**
 * @brief 使用默认电流斜率发送力矩控制命令
 * @param motor 电机对象
 * @param current_ma 带符号电流，单位 mA
 * @return 发送成功为一，否则为零
 */
uint8_t MotorM370_SetTorque(MotorM370_t *motor, int16_t current_ma)
{
    /* 校验对象后读取默认电流斜率。 */
    if (!MotorM370_Valid(motor))
    {
        return 0U;
    }
    return MotorM370_SetTorqueWithRamp(motor, current_ma, motor->config.torque_ramp);
}

/**
 * @brief 使用指定斜率发送带符号力矩电流
 * @param motor 电机对象
 * @param current_ma 带符号电流，单位 mA
 * @param ramp 电流斜率，单位 mA/s
 * @return 发送成功为一，否则为零
 */
uint8_t MotorM370_SetTorqueWithRamp(MotorM370_t *motor, int16_t current_ma, uint16_t ramp)
{
    int32_t current = current_ma;
    uint16_t magnitude;

    /* 校验对象后在宽整数中限幅，避免最小负数取反溢出。 */
    if (!MotorM370_Valid(motor))
    {
        return 0U;
    }
    if (current > MOTOR_M370_MAX_CURRENT_MA) current = MOTOR_M370_MAX_CURRENT_MA;
    if (current < -MOTOR_M370_MAX_CURRENT_MA) current = -MOTOR_M370_MAX_CURRENT_MA;
    magnitude = (uint16_t)(current < 0 ? -current : current);

    /* 力矩按电流发送，无力矩常数时不换算为牛米。 */
    X_V2_Torque_Control(motor->config.addr, MotorM370_Direction(motor, (float)current),
                        ramp, magnitude, motor->config.sync != 0U);
    return MotorM370_Record(motor, MOTOR_M370_MODE_TORQUE, (int16_t)current, 0.0f, 0.0f);
}

/**
 * @brief 使用默认加速度发送带符号速度
 * @param motor 电机对象
 * @param speed_rpm 带符号速度，单位 RPM
 * @return 发送成功为一，否则为零
 */
uint8_t MotorM370_SetSpeed(MotorM370_t *motor, float speed_rpm)
{
    /* 校验对象后读取默认加速度。 */
    if (!MotorM370_Valid(motor))
    {
        return 0U;
    }
    return MotorM370_SetSpeedWithAcc(motor, speed_rpm, motor->config.acc);
}

/**
 * @brief 使用指定加速度发送带符号速度
 * @param motor 电机对象
 * @param speed_rpm 带符号速度，单位 RPM
 * @param acc 加速度，单位 RPM/s
 * @return 发送成功为一，否则为零
 */
uint8_t MotorM370_SetSpeedWithAcc(MotorM370_t *motor, float speed_rpm, uint16_t acc)
{
    float magnitude;
    float target;

    /* 排除无效对象与非有限输入，避免浮点转整数出现未定义行为。 */
    if (!MotorM370_Valid(motor) || !MotorM370_IsFinite(speed_rpm))
    {
        return 0U;
    }

    /* 限制协议范围并按零点一 RPM 分辨率量化。 */
    magnitude = speed_rpm < 0.0f ? -speed_rpm : speed_rpm;
    if (magnitude > MOTOR_M370_MAX_RPM) magnitude = MOTOR_M370_MAX_RPM;
    magnitude = (float)(uint16_t)(magnitude * 10.0f) / 10.0f;
    target = speed_rpm < 0.0f ? -magnitude : magnitude;

    /* 发送速度命令，成功后缓存量化后的逻辑目标。 */
    X_V2_Vel_Control(motor->config.addr, MotorM370_Direction(motor, speed_rpm),
                     acc, magnitude, motor->config.sync != 0U);
    return MotorM370_Record(motor, MOTOR_M370_MODE_SPEED, 0, target, 0.0f);
}

/**
 * @brief 发送梯形加减速角度命令
 * @param motor 电机对象
 * @param angle_deg 带符号角度，单位度
 * @param relative 是否相对当前实时位置运动
 * @return 发送成功为一，否则为零
 */
static uint8_t MotorM370_SetAngle(MotorM370_t *motor, float angle_deg, uint8_t relative)
{
    float magnitude;
    float target;

    /* 排除无效对象、非有限输入及无法安全编码的角度。 */
    if (!MotorM370_Valid(motor) || !MotorM370_IsFinite(angle_deg))
    {
        return 0U;
    }
    magnitude = angle_deg < 0.0f ? -angle_deg : angle_deg;
    if (magnitude > MOTOR_M370_MAX_ANGLE_DEG)
    {
        return 0U;
    }

    /* 按零点一度分辨率记录目标，无需按步进脉冲换算。 */
    magnitude = (float)(uint32_t)(magnitude * 10.0f) / 10.0f;
    target = angle_deg < 0.0f ? -magnitude : magnitude;

    /* 绝对模式为一，相对当前实际位置为二，避免累积上一目标。 */
    X_V2_Traj_Pos_Control(motor->config.addr, MotorM370_Direction(motor, angle_deg),
                          motor->config.acc, motor->config.dec, motor->config.pos_speed_rpm,
                          magnitude, relative ? 2U : 1U, motor->config.sync != 0U);
    return MotorM370_Record(motor, MOTOR_M370_MODE_POSITION, 0, 0.0f, target);
}

/**
 * @brief 运动到相对坐标零点的绝对角度
 * @param motor 电机对象
 * @param angle_deg 带符号绝对目标角度，单位度
 * @return 发送成功为一，否则为零
 */
uint8_t MotorM370_SetAbsAngle(MotorM370_t *motor, float angle_deg)
{
    /* 选择绝对位置模式并使用对象的默认运动参数。 */
    return MotorM370_SetAngle(motor, angle_deg, 0U);
}

/**
 * @brief 从当前实际位置运动指定角度增量
 * @param motor 电机对象
 * @param angle_deg 带符号相对增量，单位度
 * @return 发送成功为一，否则为零
 */
uint8_t MotorM370_SetRelAngle(MotorM370_t *motor, float angle_deg)
{
    /* 选择相对当前实时位置模式。 */
    return MotorM370_SetAngle(motor, angle_deg, 1U);
}

/**
 * @brief 启动本电机已缓存的同步命令
 * @param motor 电机对象
 * @return 发送成功为一，否则为零
 */
uint8_t MotorM370_SyncStart(MotorM370_t *motor)
{
    /* 校验对象后发送独立的同步触发命令。 */
    if (!MotorM370_Valid(motor))
    {
        return 0U;
    }
    X_V2_Synchronous_motion(motor->config.addr);
    return X_V2_GetLastSendResult();
}
