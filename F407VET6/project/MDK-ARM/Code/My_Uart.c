/**
 * @file    My_Uart.c
 * @brief   STM32F407 HAL 串口收发与接收分发
 */

#include "My_Uart.h"

// 分发已接收的串口字节
extern void Uart_RxDispatch(UART_HandleTypeDef *huart);

volatile uint8_t Uart_RxData[UART_RX_UART_COUNT];
volatile uint8_t Uart_RxFlag[UART_RX_UART_COUNT];
volatile char Uart_RxPacket[UART_RX_UART_COUNT][UART_RX_PACKET_SIZE];

/* HAL 接收中断使用的单字节缓存。 */
static uint8_t Uart_RxByte[UART_RX_UART_COUNT];

/* F407 实际启用串口与缓存索引的固定映射。 */
static UART_HandleTypeDef *const Uart_PortList[UART_RX_UART_COUNT] =
{
    &huart1,        // 串口一，蓝牙
    &huart2,        // 串口二，串口屏
    &huart3,        // 串口三，
    &huart4,        // 串口四，电机
    &huart5,        // 串口五，M0 陀螺仪
    &huart6         // 串口六，cam
};
/**
 * @brief 获取串口句柄对应的缓存索引
 * @param huart 串口 HAL 句柄
 * @return 有效索引或 UART_RX_UART_COUNT
 */
uint8_t Uart_GetUartIndex(UART_HandleTypeDef *huart)
{
    uint8_t index;

    /* 在 F407 已启用的串口列表中匹配句柄。 */
    for (index = 0U; index < UART_RX_UART_COUNT; index++)
    {
        if (huart == Uart_PortList[index])
        {
            return index;
        }
    }

    return UART_RX_UART_COUNT;
}

/**
 * @brief 获取指定串口的最新接收字节
 * @param uart_index 串口缓存索引
 * @return 最新字节，索引无效时返回 0
 */
uint8_t Uart_GetRxByte(uint8_t uart_index)
{
    /* 校验索引后返回单字节接收缓存。 */
    if (uart_index >= UART_RX_UART_COUNT)
    {
        return 0U;
    }

    return Uart_RxByte[uart_index];
}

/**
 * @brief 重新启动单字节接收中断
 * @param huart 串口 HAL 句柄
 * @param uart_index 串口缓存索引
 * @return 无
 */
void Uart_ReArmRxIT(UART_HandleTypeDef *huart, uint8_t uart_index)
{
    /* 仅对 F407 已启用串口重新开启单字节中断接收。 */
    if ((huart != NULL) && (uart_index < UART_RX_UART_COUNT))
    {
        (void)HAL_UART_Receive_IT(huart, &Uart_RxByte[uart_index], 1U);
    }
}

/**
 * @brief 初始化串口接收中断
 * @param huart 串口 HAL 句柄
 * @return 无
 */
void Uart_Init(UART_HandleTypeDef *huart)
{
    uint8_t uart_index;

    /* 获取并校验串口对应的缓存索引。 */
    uart_index = Uart_GetUartIndex(huart);
    if (uart_index >= UART_RX_UART_COUNT)
    {
        return;
    }

    /* 清空该串口的软件接收状态。 */
    Uart_RxData[uart_index] = 0U;
    Uart_RxFlag[uart_index] = 0U;
    Uart_RxByte[uart_index] = 0U;
    Uart_RxPacket[uart_index][0] = '\0';

    /* CubeMX 已完成外设和引脚复用初始化，此处仅开启接收中断。 */
    Uart_ReArmRxIT(huart, uart_index);
}

/**
 * @brief 获取并清除接收完成标志
 * @param huart 串口 HAL 句柄
 * @return 收到完整数据包返回 1，否则返回 0
 */
uint8_t Uart_GetRxFlag(UART_HandleTypeDef *huart)
{
    uint8_t uart_index;

    /* 获取并校验串口对应的缓存索引。 */
    uart_index = Uart_GetUartIndex(huart);
    if (uart_index >= UART_RX_UART_COUNT)
    {
        return 0U;
    }

    /* 读取并清除一次性接收完成标志。 */
    if (Uart_RxFlag[uart_index] != 0U)
    {
        Uart_RxFlag[uart_index] = 0U;
        return 1U;
    }

    return 0U;
}

/**
 * @brief 获取串口接收数据包缓存
 * @param huart 串口 HAL 句柄
 * @return 数据包缓存指针，无效句柄返回 NULL
 */
volatile char *Uart_GetRxPacket(UART_HandleTypeDef *huart)
{
    uint8_t uart_index;

    /* 获取并校验串口对应的缓存索引。 */
    uart_index = Uart_GetUartIndex(huart);
    if (uart_index >= UART_RX_UART_COUNT)
    {
        return NULL;
    }

    return Uart_RxPacket[uart_index];
}

/**
 * @brief 格式化发送串口数据
 * @param huart 串口 HAL 句柄
 * @param format 格式化字符串
 * @return 无
 */
void Uart_Printf(UART_HandleTypeDef *huart, const char *format, ...)
{
    char string[128];
    va_list arg;

    /* 校验输出参数。 */
    if ((huart == NULL) || (format == NULL))
    {
        return;
    }

    /* 将可变参数格式化到本地发送缓冲区。 */
    va_start(arg, format);
    (void)vsnprintf(string, sizeof(string), format, arg);
    va_end(arg);

    /* 调用 HAL 串口发送封装输出格式化结果。 */
    (void)Uart_SendData(huart, (const uint8_t *)string, (uint16_t)strlen(string));
}

/**
 * @brief 发送指定长度的串口数据
 * @param huart 串口 HAL 句柄
 * @param buffer 待发送数据缓冲区
 * @param length 待发送数据长度
 * @return 成功发送返回长度，失败返回 0
 */
uint16_t Uart_SendData(UART_HandleTypeDef *huart, const uint8_t *buffer, uint16_t length)
{
    /* 校验句柄、数据指针和数据长度。 */
    if ((huart == NULL) || (buffer == NULL) || (length == 0U))
    {
        return 0U;
    }

    /* 仅允许访问 F407 工程中实际启用的串口。 */
    if (Uart_GetUartIndex(huart) >= UART_RX_UART_COUNT)
    {
        return 0U;
    }

    /* 使用 HAL 阻塞发送，发送成功后返回实际长度。 */
    if (HAL_UART_Transmit(huart, (uint8_t *)buffer, length, HAL_MAX_DELAY) != HAL_OK)
    {
        return 0U;
    }

    return length;
}

/**
 * @brief 等待串口发送完成
 * @param huart 串口 HAL 句柄
 * @param timeout 超时时间
 * @return 发送接口为阻塞模式时返回 1，无效句柄返回 0
 */
uint8_t Uart_WaitTransmitComplete(UART_HandleTypeDef *huart, uint32_t timeout)
{
    (void)timeout;

    /* 阻塞发送已在返回前完成，校验句柄后直接返回完成状态。 */
    if (Uart_GetUartIndex(huart) >= UART_RX_UART_COUNT)
    {
        return 0U;
    }

    return 1U;
}

/**
 * @brief 处理 HAL 串口接收完成回调
 * @param huart 完成单字节接收的串口 HAL 句柄
 * @return 无
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    uint8_t uart_index;

    /* 获取并校验产生接收事件的串口索引。 */
    uart_index = Uart_GetUartIndex(huart);
    if (uart_index >= UART_RX_UART_COUNT)
    {
        return;
    }

    /* 分发当前字节到上层解析模块。 */
    Uart_RxDispatch(huart);

    /* 重新启动下一字节的中断接收。 */
    Uart_ReArmRxIT(huart, uart_index);
}
