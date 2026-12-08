/**
 * @file imu_m0.h
 * @brief M0 单轴陀螺仪的串口接收、数据快照与航向控制接口。
 */

#ifndef IMU_M0_H
#define IMU_M0_H

#include <stdint.h>

/* M0 模块在 UART5 上使用的波特率。 */
#define IMU_M0_BAUD_RATE    115200U
/* 快照中的 Z 轴角速度已更新。 */
#define IMU_M0_UPDATE_GYRO  0x01U
/* 快照中的 Z 轴航向角已更新。 */
#define IMU_M0_UPDATE_YAW   0x02U

typedef struct
{
    int16_t rawGyroZ;  /**< Z 轴角速度原始值。 */
    float gyroZ;       /**< Z 轴角速度，单位为度每秒。 */
    int16_t rawYaw;    /**< Z 轴航向角原始值。 */
    float yaw;         /**< 传感器航向角，单位为度，未叠加软件参考偏移。 */
} IMU_M0_Data_t;

// 从 UART5 接收回调逐字节送入 M0 数据。
void IMU_M0_ProcessByte(uint8_t byte);
// 复位收帧进度，保留已经校验通过的数据和通知。
void IMU_M0_Reset(void);
// 主循环原子取走最新快照，返回更新位掩码，尚未收到的字段为零。
uint8_t IMU_M0_Take(IMU_M0_Data_t *data);
// 读取最近一次 Z 轴角速度原始值。
int16_t IMU_M0_GetRawGyroZ(void);
// 读取最近一次 Z 轴角速度，单位为度每秒。
float IMU_M0_GetGyroZ(void);
// 读取最近一次 Z 轴航向角原始值。
int16_t IMU_M0_GetRawYaw(void);
// 主循环读取叠加软件参考偏移后的航向角，单位为度。
float IMU_M0_GetYaw(void);
// 主循环将当前位置的软件航向设为指定角度。
void IMU_M0_SetYaw(float yaw);
// 主循环以当前航向建立本轮转满一圈判断的基点。
void IMU_M0_SetTurnOneCircleBase(void);
// 主循环累计净转角并在转满一圈时返回一次 1U，相邻读取间转角应小于 180 度。
uint8_t IMU_M0_IsTurnOneCircle(void);
// 主循环复位本轮转圈累计状态。
void IMU_M0_ResetTurnOneCircle(void);
// 主循环通过 UART5 发送硬件航向归零命令并保存，含两次阻塞延时。
void IMU_M0_SetYawZero(void);

#endif
