#include <stdint.h>
#include <stdio.h>

typedef struct
{
    uint8_t identifier;
} UART_HandleTypeDef;

static UART_HandleTypeDef huart4 = {4U};
static UART_HandleTypeDef *send_handle;
static uint8_t send_buffer[2];
static uint16_t send_length;

/**
 * @brief 记录灰度传感器查询发送内容
 * @param huart 串口 HAL 句柄
 * @param buffer 发送缓冲区
 * @param length 发送长度
 * @return 成功时返回发送长度
 */
uint16_t Uart_SendData(UART_HandleTypeDef *huart, const uint8_t *buffer, uint16_t length)
{
    /* 保存查询帧，供测试断言。 */
    send_handle = huart;
    send_length = length;
    send_buffer[0] = buffer[0];
    send_buffer[1] = buffer[1];
    return length;
}

#define __MY_UART_H
#define __disable_irq() ((void)0)
#define __enable_irq() ((void)0)

#include "../Code/Gray.c"

/**
 * @brief 验证固定灰度串口查询发送与数字量帧解析
 * @param 无
 * @return 成功返回 0，失败返回 1
 */
int main(void)
{
    /* 发送数字量查询并验证固定灰度串口和查询帧。 */
    Gray_SendQuery(GRAY_QUERY_DIGITAL);
    if ((send_handle != &huart4) || (send_length != 2U) ||
        (send_buffer[0] != 0x57U) || (send_buffer[1] != 0x01U))
    {
        printf("gray HAL query send failed\n");
        return 1;
    }

    /* 输入完整数字量回包并验证通道位图。 */
    Gray_ProcessByte(0x75U);
    Gray_ProcessByte(0xA5U);
    Gray_ProcessByte(0x02U);
    if ((Gray_GetDigitalByte() != 0xA5U) || (Gray_GetDigital(0U) != 1U) ||
        (Gray_GetDigital(1U) != 0U) || (Gray_GetDigital(7U) != 1U))
    {
        printf("gray digital frame parse failed\n");
        return 1;
    }

    printf("ok\n");
    return 0;
}
