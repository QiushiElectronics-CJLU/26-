/* 验证 X_V2 使用项目串口接口发送 M370 协议报文。 */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define __USART_H__ /* 使用主机串口句柄替代硬件头文件。 */
#define __IO volatile /* 保留固件变量的易变属性。 */
typedef struct { uint8_t id; } UART_HandleTypeDef;
UART_HandleTypeDef huart1 = {1U};
UART_HandleTypeDef huart3 = {3U};
static uint8_t packet[512];
static uint16_t packet_length;
static uint8_t send_failure;
static unsigned send_count;

/**
 * @brief 记录项目串口接口发送的数据
 * @param uart 串口句柄
 * @param data 待发送数据
 * @param length 数据长度
 * @return 发送长度
 */
uint16_t Uart_SendData(UART_HandleTypeDef *uart, const uint8_t *data, uint16_t length)
{
    /* 验证串口并保存报文。 */
    assert(uart == &huart3);
    send_count++;
    memcpy(packet, data, length);
    packet_length = length;
    return send_failure ? 0U : length;
}

#include "../Code/X_V2.c"

/**
 * @brief 验证 M370 手册中的力矩命令示例
 * @param 无
 * @return 成功返回零
 */
int main(void)
{
    const uint8_t expected[] = {1, 0xC5, 1, 0, 0xC8, 2, 0x58, 0, 0x0F, 0xA0, 0x6B};

    /* 验证项目串口接口收到完整的限速力矩命令。 */
    X_V2_Torque_LV_Control(1U, 1U, 200U, 600U, false, 400.0f);
    if ((packet_length != sizeof(expected)) ||
        (memcmp(packet, expected, sizeof(expected)) != 0))
    {
        puts("FAIL: Uart_SendData did not receive the expected M370 frame");
        return 1;
    }
    puts("X_V2 UART test passed");
    return 0;
}
