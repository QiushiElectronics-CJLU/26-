/**
 * @file imu_m0_test.c
 * @brief 在主机上验证 UART5 字节分发、M0 协议和航向接口。
 */

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef struct { int id; } UART_HandleTypeDef;
static UART_HandleTypeDef huart5 = {5};
static UART_HandleTypeDef huart6 = {6};
static uint32_t primask;
static unsigned events;
static unsigned fail_send;
static uint8_t sent[3][5];
/* 以测试替身提供硬件相关的串口和中断接口。 */
#define __MY_UART_H

/** @brief 读取模拟中断掩码
 * @param 无
 * @return 当前模拟中断掩码
 */
static uint32_t __get_PRIMASK(void)
{
    return primask;
}

/** @brief 模拟屏蔽中断
 * @param 无
 * @return 无
 */
static void __disable_irq(void)
{
    primask = 1U;
}

/** @brief 模拟恢复中断掩码
 * @param value 要恢复的中断掩码
 * @return 无
 */
static void __set_PRIMASK(uint32_t value)
{
    primask = value;
}

/** @brief 检查并记录归零命令
 * @param uart 发送命令的串口
 * @param bytes 待发送字节
 * @param length 待发送字节数
 * @return 模拟发送的字节数
 */
static uint16_t Uart_SendData(UART_HandleTypeDef *uart, const uint8_t *bytes, uint16_t length)
{
    assert(uart == &huart5 && length == 5 && events < 5 && events % 2 == 0);
    memcpy(sent[events / 2], bytes, length);
    ++events;
    return events == fail_send ? 0 : length;
}
/** @brief 检查归零命令间的延时
 * @param time 延时毫秒数
 * @return 无
 */
static void HAL_Delay(uint32_t time)
{
    assert((events == 1 || events == 3) && time == 100);
    ++events;
}
#include "../Code/imu_m0.c"

/* 与串口模块一致的通道数和文本包缓冲区长度。 */
#define UART_RX_UART_COUNT 6U
#define UART_RX_PACKET_SIZE 192U

volatile uint8_t Uart_RxData[UART_RX_UART_COUNT];
volatile uint8_t Uart_RxFlag[UART_RX_UART_COUNT];
volatile char Uart_RxPacket[UART_RX_UART_COUNT][UART_RX_PACKET_SIZE];
static uint8_t rx_byte;

/** @brief 获取被测串口的缓存下标
 * @param uart 接收串口
 * @return UART5 的下标或无效下标
 */
static uint8_t Uart_GetUartIndex(UART_HandleTypeDef *uart)
{
    return uart == &huart5 ? 4U : UART_RX_UART_COUNT;
}

/** @brief 读取本次注入的 UART5 字节
 * @param idx 串口缓存下标
 * @return 模拟接收字节
 */
static uint8_t Uart_GetRxByte(uint8_t idx)
{
    assert(idx == 4U);
    return rx_byte;
}

/**
 * @brief 为串口分发提供摄像头接收测试替身。
 * @param byte 当前接收的字节。
 * @return 无。
 */
void Cam_ProcessByte(uint8_t byte)
{
    (void)byte;
}

#include "../Code/My_Uart_Rx.c"

/** @brief 将原始字节依次注入真实的接收分发函数
 * @param frame 要注入的原始字节
 * @param length 要注入的字节数
 * @return 无
 */
static void feed(const uint8_t *frame, unsigned length)
{
    for (unsigned idx = 0; idx < length; ++idx)
    {
        rx_byte = frame[idx];
        Uart_RxDispatch(&huart5);
    }
}

/** @brief 构造并注入一帧校验正确的 M0 数据
 * @param type M0 帧类型
 * @param raw 原始采样值的位模式
 * @return 无
 */
static void sample(uint8_t type, uint16_t raw)
{
    uint8_t frame[5] = {0x5a, type, (uint8_t)raw, (uint8_t)(raw >> 8), 0};
    frame[4] = (uint8_t)(frame[0] + frame[1] + frame[2] + frame[3]);
    feed(frame, sizeof(frame));
}

/** @brief 验证 M0 接收与航向接口
 * @param 无
 * @return 所有检查通过时返回零
 */
int main(void)
{
    IMU_M0_Data_t data;
    const uint8_t bracket[] = {'[', 'X', ']'};
    const uint8_t noise[] = {0x55, 0x5a, 0x00, 0x5a, 0xbb, 0x00, 0x20, 0x00};
    const uint8_t truncated[] = {0x5a, 0xaa, 0x01};
    const uint8_t bad[] = {0x5a, 0xbb, 0x00, 0x00, 0x14};
    const uint8_t cmds[3][5] = {{0x55, 0xaa, 0x13, 0x8e, 0x5f},
                               {0x55, 0xaa, 0x15, 0x00, 0x00},
                               {0x55, 0xaa, 0x00, 0x00, 0x00}};
    /* UART5 字节专用于 M0，丢弃噪声并从截断帧恢复。 */
    feed(bracket, sizeof(bracket));
    assert(Uart_RxFlag[4] == 0U);
    assert(IMU_M0_Take(&data) == 0);
    feed(noise, sizeof(noise));
    assert(IMU_M0_GetRawYaw() == 0 && IMU_M0_Take(&data) == 0);
    feed(truncated, sizeof(truncated));
    sample(0xbb, 0xc000);
    assert(IMU_M0_Take(NULL) == 0);
    assert(IMU_M0_Take(&data) == IMU_M0_UPDATE_YAW && data.rawYaw == -16384);
    assert(data.yaw == -90.0f);
    assert(IMU_M0_Take(&data) == 0);

    /* 校验不同帧的快照和通知位，以及取数后恢复中断掩码。 */
    primask = 1;
    sample(0xaa, 0x8000);
    sample(0xbb, 0x4000);
    feed(bad, sizeof(bad));
    assert(IMU_M0_Take(&data) == (IMU_M0_UPDATE_YAW | IMU_M0_UPDATE_GYRO));
    assert(data.rawYaw == 16384 && data.yaw == 90.0f);
    assert(data.rawGyroZ == -32768 && data.gyroZ == -2000.0f);
    assert(IMU_M0_GetRawGyroZ() == -32768 && IMU_M0_GetGyroZ() == -2000.0f);
    assert(primask == 1);
    feed(truncated, sizeof(truncated));
    IMU_M0_Reset();
    assert(primask == 1 && IMU_M0_GetRawYaw() == 16384);
    primask = 0;

    /* 校验软件设角、航向跨界及单次转圈通知。 */
    IMU_M0_SetYaw(-90.0f);
    assert(IMU_M0_GetYaw() == -90.0f);
    IMU_M0_SetYaw(181.0f);
    assert(IMU_M0_GetYaw() == -90.0f);
    IMU_M0_SetTurnOneCircleBase();
    sample(0xbb, 0x8000);
    assert(IMU_M0_IsTurnOneCircle() == 0);
    sample(0xbb, 0xc000);
    assert(IMU_M0_IsTurnOneCircle() == 0);
    sample(0xbb, 0x0000);
    assert(IMU_M0_IsTurnOneCircle() == 0);
    sample(0xbb, 0x4000);
    assert(IMU_M0_IsTurnOneCircle() == 1);
    assert(IMU_M0_IsTurnOneCircle() == 0);
    IMU_M0_ResetTurnOneCircle();

    /* 校验发送失败处理，以及成功时的命令与延时顺序。 */
    fail_send = 1;
    IMU_M0_SetYawZero();
    assert(events == 1 && IMU_M0_GetYaw() == -90.0f);
    events = 0;
    fail_send = 0;
    IMU_M0_SetYawZero();
    assert(events == 5 && memcmp(cmds, sent, sizeof(sent)) == 0);
    assert(IMU_M0_GetYaw() == 90.0f);
    assert(Uart_RxFlag[4] == 0U);
    puts("imu_m0 and UART5 dispatch: all cases passed");
}
