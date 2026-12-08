#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef struct
{
    uint8_t identifier;
} UART_HandleTypeDef;

UART_HandleTypeDef huart4 = {4U};

static uint8_t send_buffer[3U][5U];
static uint16_t send_length[3U];
static uint8_t send_count;
static uint8_t send_fail_index;

/**
 * @brief 记录 JY901B 配置帧并模拟发送结果
 * @param huart 串口句柄
 * @param buffer 待发送的数据缓冲区
 * @param length 待发送的数据长度
 * @return 成功时返回发送长度；指定失败序号时返回 0
 */
uint16_t Uart_SendData(UART_HandleTypeDef *huart, const uint8_t *buffer, uint16_t length)
{
    (void)huart;

    /* 保存发送帧，供测试逐字节比较。 */
    if (send_count < 3U)
    {
        send_length[send_count] = length;
        memcpy(send_buffer[send_count], buffer, length);
    }

    /* 记录本次发送并按测试配置模拟失败。 */
    send_count++;
    if (send_count == send_fail_index)
    {
        return 0U;
    }

    return length;
}

#define __STM32F4xx_H
#define __USART_H__
#define __MY_UART_H
#define __get_PRIMASK() 0U
#define __disable_irq() ((void)0)
#define __set_PRIMASK(value) ((void)(value))

#include "../Code/jy901b.c"

/**
 * @brief 验证固定 UART4 的 Yaw 置零命令顺序与发送失败中止行为
 * @param 无
 * @return 成功返回 0，失败返回 1
 */
int main(void)
{
    static const uint8_t expected[3U][5U] =
    {
        {0xFFU, 0xAAU, 0x69U, 0x88U, 0xB5U},
        {0xFFU, 0xAAU, 0x01U, 0x04U, 0x00U},
        {0xFFU, 0xAAU, 0x00U, 0x00U, 0x00U}
    };

    /* 成功时必须依次发送解锁、航向角置零与保存帧。 */
    send_fail_index = 0U;
    if (JY901B_SetYawZero() != 1U)
    {
        return 1;
    }

    if ((send_count != 3U) || (memcmp(send_buffer, expected, sizeof(expected)) != 0) ||
        (send_length[0U] != 5U) || (send_length[1U] != 5U) || (send_length[2U] != 5U))
    {
        return 1;
    }

    /* 第二帧发送失败时不得继续发送保存帧。 */
    send_count = 0U;
    send_fail_index = 2U;
    if ((JY901B_SetYawZero() != 0U) || (send_count != 2U))
    {
        return 1;
    }

    printf("ok\n");
    return 0;
}
