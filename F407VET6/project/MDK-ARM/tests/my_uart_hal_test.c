#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef struct
{
    uint8_t identifier;
} UART_HandleTypeDef;

typedef enum
{
    HAL_OK = 0,
    HAL_ERROR = 1
} HAL_StatusTypeDef;

#define HAL_MAX_DELAY 0xFFFFFFFFU

UART_HandleTypeDef huart1 = {1U};
UART_HandleTypeDef huart2 = {2U};
UART_HandleTypeDef huart3 = {3U};
UART_HandleTypeDef huart4 = {4U};
UART_HandleTypeDef huart5 = {5U};
UART_HandleTypeDef huart6 = {6U};

static UART_HandleTypeDef *receive_handle;
static uint8_t *receive_buffer;
static uint8_t receive_size;
static uint8_t receive_count;
static UART_HandleTypeDef *transmit_handle;
static uint8_t transmit_buffer[16];
static uint16_t transmit_size;
static UART_HandleTypeDef *dispatch_handle;

#define __USART_H__

#include "../Code/My_Uart_Rx.h"

/**
 * @brief 记录 HAL 接收中断启动参数
 * @param huart 串口句柄
 * @param data 接收缓冲区
 * @param size 接收长度
 * @return HAL 状态
 */
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *huart, uint8_t *data, uint16_t size)
{
    /* 保存接收中断参数，供测试断言。 */
    receive_handle = huart;
    receive_buffer = data;
    receive_size = (uint8_t)size;
    receive_count++;
    return HAL_OK;
}

/**
 * @brief 记录 HAL 阻塞发送参数
 * @param huart 串口句柄
 * @param data 发送缓冲区
 * @param size 发送长度
 * @param timeout 超时时间
 * @return HAL 状态
 */
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *huart, uint8_t *data, uint16_t size, uint32_t timeout)
{
    (void)timeout;

    /* 保存发送内容，供测试断言。 */
    transmit_handle = huart;
    transmit_size = size;
    memcpy(transmit_buffer, data, size);
    return HAL_OK;
}

/**
 * @brief 记录接收字节分发目标
 * @param huart 串口句柄
 * @return 无
 */
void Uart_RxDispatch(UART_HandleTypeDef *huart)
{
    /* 保存分发句柄，验证回调来源。 */
    dispatch_handle = huart;
}

#include "../Code/My_Uart.c"

/**
 * @brief 验证 HAL 串口句柄映射与收发回调
 * @param 无
 * @return 成功返回 0，失败返回 1
 */
int main(void)
{
    const uint8_t message[] = {0x11U, 0x22U, 0x33U};

    /* 六个 F407 串口句柄必须映射到连续索引。 */
    if (Uart_GetUartIndex(&huart1) != 0U || Uart_GetUartIndex(&huart6) != 5U ||
        Uart_GetUartIndex(NULL) != UART_RX_UART_COUNT)
    {
        printf("UART handle index mapping failed\n");
        return 1;
    }

    /* 初始化必须为指定句柄启动单字节接收中断。 */
    Uart_Init(&huart2);
    if (receive_handle != &huart2 || receive_buffer == NULL || receive_size != 1U || receive_count != 1U)
    {
        printf("UART receive interrupt initialization failed\n");
        return 1;
    }

    /* 发送必须使用 HAL 并保留原始数据内容。 */
    if (Uart_SendData(&huart3, message, sizeof(message)) != sizeof(message) ||
        transmit_handle != &huart3 || transmit_size != sizeof(message) ||
        memcmp(transmit_buffer, message, sizeof(message)) != 0)
    {
        printf("UART HAL transmit failed\n");
        return 1;
    }

    /* 接收完成回调必须分发数据并重新启动接收中断。 */
    HAL_UART_RxCpltCallback(&huart2);
    if (dispatch_handle != &huart2 || receive_handle != &huart2 || receive_count != 2U)
    {
        printf("UART receive callback dispatch failed\n");
        return 1;
    }

    printf("ok\n");
    return 0;
}
