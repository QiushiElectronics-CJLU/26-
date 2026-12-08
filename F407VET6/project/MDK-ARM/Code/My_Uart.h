/**
 * @file    My_Uart.h
 * @brief   STM32F407 HAL 串口收发接口
 */

#ifndef __MY_UART_H
#define __MY_UART_H

#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "usart.h"

/* F407 工程启用的串口数量。 */
#define UART_RX_UART_COUNT 6U
/* 单包缓存容量，容纳摄像头二十一字段及分隔空格，含终止符。 */
#define UART_RX_PACKET_SIZE 192U

extern volatile uint8_t Uart_RxData[UART_RX_UART_COUNT];
extern volatile uint8_t Uart_RxFlag[UART_RX_UART_COUNT];
extern volatile char Uart_RxPacket[UART_RX_UART_COUNT][UART_RX_PACKET_SIZE];

// 初始化串口接收中断
void Uart_Init(UART_HandleTypeDef *huart);
// 获取并清除接收完成标志
uint8_t Uart_GetRxFlag(UART_HandleTypeDef *huart);
// 获取串口接收数据包缓存
volatile char *Uart_GetRxPacket(UART_HandleTypeDef *huart);
// 格式化发送串口数据
void Uart_Printf(UART_HandleTypeDef *huart, const char *format, ...);
// 发送指定长度的串口数据
uint16_t Uart_SendData(UART_HandleTypeDef *huart, const uint8_t *buffer, uint16_t length);
// 等待串口发送完成
uint8_t Uart_WaitTransmitComplete(UART_HandleTypeDef *huart, uint32_t timeout);
// 获取串口句柄对应的缓存索引
uint8_t Uart_GetUartIndex(UART_HandleTypeDef *huart);
// 获取指定串口的最新接收字节
uint8_t Uart_GetRxByte(uint8_t uart_index);
// 重新启动单字节接收中断
void Uart_ReArmRxIT(UART_HandleTypeDef *huart, uint8_t uart_index);

#endif
