/**
 * @file imu_m0.c
 * @brief 按 M0 串口例程解析 Z 轴数据，并提供软件航向参考与硬件归零。
 */

#include "imu_m0.h"
#include "My_Uart.h"

/* 缓存帧头、类型、低字节、高字节及末尾校验和。 */
static uint8_t frame[5];
static uint8_t frame_idx;
static volatile int16_t raw_gyro_z;
static volatile int16_t raw_yaw;
static volatile uint8_t update_flag;
static float yaw_offset;
static float turn_last_yaw;
static float turn_accumulated_yaw;
static uint8_t turn_active_state;

static const uint8_t unlock_cmd[] = {0x55U, 0xAAU, 0x13U, 0x8EU, 0x5FU};
static const uint8_t zero_cmd[] = {0x55U, 0xAAU, 0x15U, 0x00U, 0x00U};
static const uint8_t save_cmd[] = {0x55U, 0xAAU, 0x00U, 0x00U, 0x00U};

/* M0 数据帧的同步字节。 */
#define IMU_M0_FRAME_HEAD      0x5AU
/* Z 轴角速度数据帧类型。 */
#define IMU_M0_TYPE_GYRO       0xAAU
/* 航向角数据帧类型。 */
#define IMU_M0_TYPE_YAW        0xBBU
/* 将原始角速度换算为度每秒。 */
#define IMU_M0_GYRO_SCALE      (2000.0f / 32768.0f)
/* 将原始航向角换算为度。 */
#define IMU_M0_YAW_SCALE       (180.0f / 32768.0f)
/* 航向角绝对值上限。 */
#define IMU_M0_HALF_TURN_DEG   180.0f
/* 一整圈的角度及航向跨界补偿量。 */
#define IMU_M0_FULL_TURN_DEG   360.0f
/* 解锁后及归零后的等待时间，单位为毫秒。 */
#define IMU_M0_CMD_DELAY_MS    100U
/* M0 使用 UART5 串口。 */
#define IMU_M0_UART            (&huart5)

/**
 * @brief 将航向或航向差环绕至负 180 至 180 度
 * @param yaw 输入角度，范围为负 540 至 540 度
 * @return 环绕后的角度，单位为度
 */
static float IMU_M0_WrapYaw(float yaw)
{
    /* 软件偏移加和的范围最多超出目标区间一整圈。 */
    if (yaw > IMU_M0_HALF_TURN_DEG)
    {
        return yaw - IMU_M0_FULL_TURN_DEG;
    }
    if (yaw < -IMU_M0_HALF_TURN_DEG)
    {
        return yaw + IMU_M0_FULL_TURN_DEG;
    }
    return yaw;
}

/**
 * @brief 处理 UART5 收到的一个 M0 数据字节
 * @param byte 接收到的字节
 * @return 无
 */
void IMU_M0_ProcessByte(uint8_t byte)
{
    uint8_t checksum;
    uint8_t idx;
    int16_t raw;

    /* 同步帧头与类型字节，连续帧头时保留最近一个。 */
    if (frame_idx == 0U)
    {
        if (byte == IMU_M0_FRAME_HEAD)
        {
            frame[frame_idx++] = byte;
        }
        return;
    }
    if ((frame_idx == 1U) && (byte != IMU_M0_TYPE_GYRO) && (byte != IMU_M0_TYPE_YAW))
    {
        frame_idx = (byte == IMU_M0_FRAME_HEAD) ? 1U : 0U;
        return;
    }

    /* 按定长协议收集载荷及末尾校验字节。 */
    frame[frame_idx++] = byte;
    if (frame_idx < sizeof(frame))
    {
        return;
    }
    frame_idx = 0U;
    checksum = (uint8_t)(frame[0] + frame[1] + frame[2] + frame[3]);

    /* 失步时保留可能属于下一帧的后缀。 */
    if (checksum != byte)
    {
        for (idx = 2U; idx < sizeof(frame); ++idx)
        {
            if (frame[idx] == IMU_M0_FRAME_HEAD)
            {
                if ((idx == (sizeof(frame) - 1U)) ||
                    (frame[idx + 1U] == IMU_M0_TYPE_GYRO) ||
                    (frame[idx + 1U] == IMU_M0_TYPE_YAW))
                {
                    for (; idx < sizeof(frame); ++idx)
                    {
                        frame[frame_idx++] = frame[idx];
                    }
                    break;
                }
            }
        }
        return;
    }

    /* UART5 是唯一生产者，先保存有效原始值，再发布对应更新位。 */
    raw = (int16_t)(((uint16_t)frame[3] << 8U) | frame[2]);
    if (frame[1] == IMU_M0_TYPE_GYRO)
    {
        raw_gyro_z = raw;
        update_flag |= IMU_M0_UPDATE_GYRO;
    }
    else
    {
        raw_yaw = raw;
        update_flag |= IMU_M0_UPDATE_YAW;
    }
}

/**
 * @brief 复位收帧进度
 * @param 无
 * @return 无
 */
void IMU_M0_Reset(void)
{
    uint32_t primask = __get_PRIMASK();

    /* 在临界区内丢弃未接收完整的帧。 */
    __disable_irq();
    frame_idx = 0U;
    __set_PRIMASK(primask);
}

/**
 * @brief 原子取出最新数据并消费更新通知
 * @param data 接收快照的指针，允许传入空指针
 * @return IMU_M0_UPDATE_* 的位掩码，零表示无更新或指针为空
 */
uint8_t IMU_M0_Take(IMU_M0_Data_t *data)
{
    uint32_t primask;
    uint8_t flags;
    int16_t gyro_sample;
    int16_t yaw_sample;

    /* 空指针调用保留待取的数据。 */
    if (data == NULL)
    {
        return 0U;
    }

    /* 在同一临界区检查通知、复制原始快照并清除标志。 */
    primask = __get_PRIMASK();
    __disable_irq();
    flags = update_flag;
    if (flags == 0U)
    {
        __set_PRIMASK(primask);
        return 0U;
    }
    gyro_sample = raw_gyro_z;
    yaw_sample = raw_yaw;
    update_flag = 0U;
    __set_PRIMASK(primask);

    /* 恢复中断后再换算物理单位。 */
    data->rawGyroZ = gyro_sample;
    data->gyroZ = (float)gyro_sample * IMU_M0_GYRO_SCALE;
    data->rawYaw = yaw_sample;
    data->yaw = (float)yaw_sample * IMU_M0_YAW_SCALE;
    return flags;
}

/**
 * @brief 读取最近一次 Z 轴角速度原始值
 * @param 无
 * @return 最近一次通过校验的原始值
 */
int16_t IMU_M0_GetRawGyroZ(void)
{
    /* 在同一临界区取得标量并恢复原中断状态。 */
    uint32_t primask = __get_PRIMASK();
    int16_t raw;

    __disable_irq();
    raw = raw_gyro_z;
    __set_PRIMASK(primask);
    return raw;
}

/**
 * @brief 读取最近一次 Z 轴角速度
 * @param 无
 * @return 角速度，单位为度每秒
 */
float IMU_M0_GetGyroZ(void)
{
    /* 以最近一次原始样本换算角速度。 */
    return (float)IMU_M0_GetRawGyroZ() * IMU_M0_GYRO_SCALE;
}

/**
 * @brief 读取最近一次 Z 轴航向角原始值
 * @param 无
 * @return 最近一次通过校验的原始值
 */
int16_t IMU_M0_GetRawYaw(void)
{
    /* 在同一临界区取得标量并恢复原中断状态。 */
    uint32_t primask = __get_PRIMASK();
    int16_t raw;

    __disable_irq();
    raw = raw_yaw;
    __set_PRIMASK(primask);
    return raw;
}

/**
 * @brief 读取应用软件参考偏移后的航向角
 * @param 无
 * @return 范围为负 180 至 180 度的航向角
 */
float IMU_M0_GetYaw(void)
{
    /* 基于最近一次传感器航向应用软件参考。 */
    return IMU_M0_WrapYaw((float)IMU_M0_GetRawYaw() * IMU_M0_YAW_SCALE + yaw_offset);
}

/**
 * @brief 将当前位置的软件航向设为指定角度
 * @param yaw 目标航向角，单位为度，范围为负 180 至 180
 * @return 无
 */
void IMU_M0_SetYaw(float yaw)
{
    /* 拒绝超出航向范围的值和非数值。 */
    if (!((yaw >= -IMU_M0_HALF_TURN_DEG) && (yaw <= IMU_M0_HALF_TURN_DEG)))
    {
        return;
    }

    /* 以传感器航向重新设置偏移，并重置转圈基准。 */
    yaw_offset = yaw - (float)IMU_M0_GetRawYaw() * IMU_M0_YAW_SCALE;
    IMU_M0_ResetTurnOneCircle();
}

/**
 * @brief 建立本轮转满一圈判断的航向基点
 * @param 无
 * @return 无
 */
void IMU_M0_SetTurnOneCircleBase(void)
{
    /* 以当前航向开始新一轮转角累计。 */
    turn_last_yaw = IMU_M0_GetYaw();
    turn_accumulated_yaw = 0.0f;
    turn_active_state = 1U;
}

/**
 * @brief 累计带方向的转角并判断是否转满一圈
 * @param 无
 * @return 转满一圈时返回 1U，其余情况返回 0U
 */
uint8_t IMU_M0_IsTurnOneCircle(void)
{
    float current_yaw;

    /* 设置基点后才开始累计。 */
    if (turn_active_state == 0U)
    {
        return 0U;
    }

    /* 修正跨越正负 180 度边界的角差，反向旋转抵消已累计角度。 */
    current_yaw = IMU_M0_GetYaw();
    turn_accumulated_yaw += IMU_M0_WrapYaw(current_yaw - turn_last_yaw);
    turn_last_yaw = current_yaw;

    /* 一整圈只报告一次，下一轮需要重新设置基点。 */
    if ((turn_accumulated_yaw >= IMU_M0_FULL_TURN_DEG) ||
        (turn_accumulated_yaw <= -IMU_M0_FULL_TURN_DEG))
    {
        IMU_M0_ResetTurnOneCircle();
        return 1U;
    }
    return 0U;
}

/**
 * @brief 复位本轮转圈累计状态
 * @param 无
 * @return 无
 */
void IMU_M0_ResetTurnOneCircle(void)
{
    /* 停止累计并清除上一轮基点和转角。 */
    turn_active_state = 0U;
    turn_last_yaw = 0.0f;
    turn_accumulated_yaw = 0.0f;
}

/**
 * @brief 通过 UART5 发送 M0 航向归零命令并请求保存
 * @param 无
 * @return 无
 */
void IMU_M0_SetYawZero(void)
{
    /* 解锁后等待 M0 进入可配置状态。 */
    if (Uart_SendData(IMU_M0_UART, unlock_cmd, sizeof(unlock_cmd)) != sizeof(unlock_cmd))
    {
        return;
    }
    HAL_Delay(IMU_M0_CMD_DELAY_MS);

    /* 归零命令发出后等待设备处理，再发送保存命令。 */
    if (Uart_SendData(IMU_M0_UART, zero_cmd, sizeof(zero_cmd)) != sizeof(zero_cmd))
    {
        return;
    }
    HAL_Delay(IMU_M0_CMD_DELAY_MS);
    (void)Uart_SendData(IMU_M0_UART, save_cmd, sizeof(save_cmd));

    /* 归零命令已发出，恢复传感器参考并清除转圈累计。 */
    yaw_offset = 0.0f;
    IMU_M0_ResetTurnOneCircle();
}
