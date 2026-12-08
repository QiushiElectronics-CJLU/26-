/**
 * @file    My_Uart_Rx.h
 * @brief   串口接收数据包解析接口。
 */

#ifndef __MY_UART_RX_H
#define __MY_UART_RX_H

#include "My_Uart.h"

/* USART1 完整帧识别出的蓝牙命令。 */
typedef enum
{
    UART_RX_BLE_NONE = 0,
    UART_RX_BLE_START,
    UART_RX_BLE_SIDE_LEFT,
    UART_RX_BLE_SIDE_RIGHT,
    UART_RX_BLE_STOP,
    UART_RX_BLE_FREE,
    UART_RX_BLE_OPEN,
    UART_RX_BLE_CLOSE,
    /* 出发区命令按 1 至 4 连续排列。 */
    UART_RX_BLE_START_ZONE_1,
    UART_RX_BLE_START_ZONE_2,
    UART_RX_BLE_START_ZONE_3,
    UART_RX_BLE_START_ZONE_4
} Uart_RxBleCommand;

// 分发串口接收字节到对应解析模块
void Uart_RxDispatch(UART_HandleTypeDef *huart);
// 原子取得并消费一条已识别的蓝牙命令。
Uart_RxBleCommand Uart_RxTakeBleCommand(void);

#endif
