/**
 * @file    pid_test.h
 * @brief   独立 PID 调试与蓝牙协议接口。
 */
#ifndef PID_TEST_H
#define PID_TEST_H

#include <stdint.h>

/* 按当前被控量更新私有 PID 并返回控制量。 */
float PID_Test_Calculate(float input);
/* 从 USART1 字节流接收并解析 AI PID 文本命令。 */
void PID_Test_Bluetooth_Rx(uint8_t byte);
/* 发送 AI PID 状态或当前采样遥测。 */
void PID_Test_Bluetooth_Tx(void);
#endif
