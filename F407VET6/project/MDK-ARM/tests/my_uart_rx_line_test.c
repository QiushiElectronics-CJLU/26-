#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef struct
{
    uint8_t id;
} UART_HandleTypeDef;

/* 为主机测试提供 UART 接口依赖，仍编译真实串口解析实现。 */
#define UART_RX_UART_COUNT 6U
#define UART_RX_PACKET_SIZE 192U
#define __MY_UART_H
#include "../Code/My_Uart_Rx.h"
#include "../Code/imu_m0.h"
#include "../Task/pid_test.h"

UART_HandleTypeDef huart1 = {1U};
UART_HandleTypeDef huart2 = {2U};
UART_HandleTypeDef huart3 = {3U};
UART_HandleTypeDef huart4 = {4U};
UART_HandleTypeDef huart5 = {5U};
UART_HandleTypeDef huart6 = {6U};
volatile uint8_t Uart_RxData[UART_RX_UART_COUNT];
volatile uint8_t Uart_RxFlag[UART_RX_UART_COUNT];
volatile char Uart_RxPacket[UART_RX_UART_COUNT][UART_RX_PACKET_SIZE];
static uint8_t test_rx_byte;
static char test_pid_rx_bytes[64];
static uint8_t test_pid_rx_idx;

/* 断言失败时报告表达式及行号。 */
#define RX_LINE_CHECK(condition) \
    do { if (!(condition)) { printf("FAIL line %d: %s\n", __LINE__, #condition); return 1; } } while (0)

/**
 * @brief 将 UART 句柄转换为测试缓存索引。
 * @param huart 待查询的 UART 句柄。
 * @return 有效索引或 UART_RX_UART_COUNT。
 */
uint8_t Uart_GetUartIndex(UART_HandleTypeDef *huart)
{
    if (huart == &huart1) return 0U;
    if (huart == &huart2) return 1U;
    if (huart == &huart3) return 2U;
    if (huart == &huart4) return 3U;
    if (huart == &huart5) return 4U;
    if (huart == &huart6) return 5U;
    return UART_RX_UART_COUNT;
}

/**
 * @brief 返回最近一次注入的 UART 接收字节。
 * @param uart_index UART 接收缓存索引。
 * @return 最近注入的字节。
 */
uint8_t Uart_GetRxByte(uint8_t uart_index)
{
    (void)uart_index;
    return test_rx_byte;
}

/**
 * @brief 提供 M0 字节处理测试替身。
 * @param byte 接收到的传感器字节。
 * @return 无。
 */
void IMU_M0_ProcessByte(uint8_t byte)
{
    (void)byte;
}

/**
 * @brief 记录分发给 PID 调试接收状态机的原始字节。
 * @param byte USART1 当前接收字节。
 * @return 无。
 */
void PID_Test_Bluetooth_Rx(uint8_t byte)
{
    if (test_pid_rx_idx < sizeof(test_pid_rx_bytes) - 1U)
    {
        test_pid_rx_bytes[test_pid_rx_idx] = (char)byte;
        test_pid_rx_idx++;
        test_pid_rx_bytes[test_pid_rx_idx] = '\0';
    }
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

/**
 * @brief 注入单字节并分发到指定 UART 的真实解析器。
 * @param huart 接收该字节的 UART 句柄。
 * @param byte 注入的 UART 字节。
 * @return 无。
 */
static void feed_byte(UART_HandleTypeDef *huart, uint8_t byte)
{
    test_rx_byte = byte;
    Uart_RxDispatch(huart);
}

/**
 * @brief 验证 UART 方括号帧和超长数据恢复。
 * @param 无。
 * @return 所有检查通过返回零，否则返回一。
 */
int main(void)
{
    const char ble_line[] = "SETPOINT:90\n";
    const char legacy_frame[] = "[frame]";
    uint16_t idx;

    /* UART1 原始换行命令逐字节交给 PID 接收函数。 */
    for (idx = 0U; idx < sizeof(ble_line) - 1U; idx++)
    {
        feed_byte(&huart1, (uint8_t)ble_line[idx]);
    }
    RX_LINE_CHECK(Uart_RxFlag[0] == 0U);
    RX_LINE_CHECK(strcmp(test_pid_rx_bytes, ble_line) == 0);

    /* UART2 保持相同的方括号帧格式。 */
    for (idx = 0U; idx < sizeof(legacy_frame) - 1U; idx++)
    {
        feed_byte(&huart2, (uint8_t)legacy_frame[idx]);
    }
    RX_LINE_CHECK(Uart_RxFlag[1] == 1U);
    RX_LINE_CHECK(strcmp((const char *)Uart_RxPacket[1], "frame") == 0);

    /* UART2 超长帧丢弃后，应能从下一个帧头重新同步。 */
    Uart_RxFlag[1] = 0U;
    for (idx = 0U; idx < UART_RX_PACKET_SIZE; idx++)
    {
        feed_byte(&huart2, (uint8_t)'X');
    }
    RX_LINE_CHECK(Uart_RxFlag[1] == 0U);
    feed_byte(&huart2, (uint8_t)'[');
    feed_byte(&huart2, (uint8_t)'O');
    feed_byte(&huart2, (uint8_t)'K');
    feed_byte(&huart2, (uint8_t)']');
    RX_LINE_CHECK(Uart_RxFlag[1] == 1U);
    RX_LINE_CHECK(strcmp((const char *)Uart_RxPacket[1], "OK") == 0);

    puts("PASS: UART1 raw PID byte dispatch, UART2 bracket framing, and oversized frame recovery");
    return 0;
}
