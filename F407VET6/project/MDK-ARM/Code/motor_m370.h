/* M370 上层控制接口：通过 X_V2 与项目 USART3 发送接口控制电机。 */
#ifndef MOTOR_M370_H
#define MOTOR_M370_H

#include "motor_m370_data.h"

/*
 * 使用前先调用 MX_USART3_UART_Init()，PB10 为发送引脚，PB11 为接收引脚。
 * MotorM370_t motor;
 * MotorM370_Init(&motor, 1U, 0U);
 * MotorM370_Enable(&motor);
 * MotorM370_SetTorque(&motor, -500);    // 负方向，电流五百毫安
 * MotorM370_SetSpeed(&motor, 100.0f);   // 正方向，一百 RPM
 * MotorM370_SetAbsAngle(&motor, 90.0f); // 绝对九十度
 * MotorM370_SetRelAngle(&motor, -2.0f); // 从当前位置反向运动两度
 * MotorM370_Stop(&motor);
 *
 * 所有接口返回一表示成功，零表示参数无效或发送失败。
 * 发送成功仅表示串口传输完成，不表示电机应答或运动完成。
 * 正数为 CW、负数为 CCW，dir_reverse 为一时方向对调。
 * 多电机调用需串行执行，不在中断中调用阻塞发送接口。
 * 电机需配置张大头串口协议、115200 波特率、固定 0x6B 校验；
 * GearRat 应与实际减速比一致，默认参数不会修改电机内的 GearRat。
 */

// 使用软件默认参数初始化对象，指定地址与安装方向，不发送命令
uint8_t MotorM370_Init(MotorM370_t *motor, uint8_t addr, uint8_t dir_reverse);
// 使用自定义参数初始化对象，不发送命令
uint8_t MotorM370_InitWithConfig(MotorM370_t *motor, const MotorM370_Config_t *config);
// 立即发送使能命令
uint8_t MotorM370_Enable(MotorM370_t *motor);
// 立即发送失能命令并清除运动目标
uint8_t MotorM370_Disable(MotorM370_t *motor);
// 立即停止电机，忽略对象中的同步标志
uint8_t MotorM370_Stop(MotorM370_t *motor);
// 使用默认电流斜率发送带符号力矩电流，单位 mA
uint8_t MotorM370_SetTorque(MotorM370_t *motor, int16_t current_ma);
// 使用指定电流斜率发送力矩命令，斜率单位 mA/s
uint8_t MotorM370_SetTorqueWithRamp(MotorM370_t *motor, int16_t current_ma, uint16_t ramp);
// 使用默认加速度发送带符号速度，单位 RPM
uint8_t MotorM370_SetSpeed(MotorM370_t *motor, float speed_rpm);
// 使用指定加速度发送速度命令，加速度单位 RPM/s
uint8_t MotorM370_SetSpeedWithAcc(MotorM370_t *motor, float speed_rpm, uint16_t acc);
// 使用梯形加减速运动到绝对角度，单位度
uint8_t MotorM370_SetAbsAngle(MotorM370_t *motor, float angle_deg);
// 使用梯形加减速从当前实时位置运动指定增量，单位度
uint8_t MotorM370_SetRelAngle(MotorM370_t *motor, float angle_deg);
// 触发本地址缓存的同步命令
uint8_t MotorM370_SyncStart(MotorM370_t *motor);

#endif
