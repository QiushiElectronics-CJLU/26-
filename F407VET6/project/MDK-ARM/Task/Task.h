/* 小车任务调度接口，使用场地雷达坐标、视觉和航向控制动作。 */
#ifndef __TASK_H
#define __TASK_H

#include "stm32f4xx_hal.h"
#include "task_data.h"
#include "usart.h"
#include "My_Uart.h"
#include "PID.H"
#include "Servo.h"
#include "imu_m0.h"
#include "PID_test.h"

/* ==================== 初始化 ==================== */
// 初始化舵机、电机和 OLED 发车配置显示。
void Task_Init(void);
// 初始化机械臂新一号、二号舵机并设置开闸角度。
void Task_Servo_Init(void);
// 按一百毫秒间隔依次使能三台 M370 电机，再将轮速设为零。
void Task_Motor_Init(void);

/* ==================== 定时 ==================== */
// 产生各周期任务使用的定时标志位。
void Task_Timer(void);
// 返回定时器累计的毫秒数。
uint32_t Task_GetTickMs(void);
// 累计调用次数。达到指定次数或传入零时清零并返回 1，否则返回 0。
uint8_t Task_Delay(uint32_t target_counter);

/* ==================== 底盘控制 ==================== */
// 设置三轴底盘速度并触发电机任务。
void Task_Motor_Flag(float x, float y, float w);
// 处理急停和速度请求，计算并下发三轮速度。
void Task_Motor(void);
// 计算两个航向之间的最短角度误差。
float Task_GetAngleError(float target_angle, float current_angle);
// 周期调用以转到绝对航向。连续十次误差小于允许值时请求停车并返回 1，否则返回 2。
uint8_t Task_TurnToAngle(float target_angle);

/* ==================== 机械臂控制 ==================== */
// 根据动作标志执行机械臂开关闸。
void Task_Servo_Arm(void);

/* ==================== 任务流程 ==================== */
// 发车前消费按键事件、显示场地参数并处理发车请求。
void Task_PreStart(void);
// 按出发区转向后倒车出门，运动至场地中心并原地转一圈。
void Task_Start(void);
// 首次抓取绿色，后续按最近目标搜索，内部保留原优先级搜索入口。
void Task_FineTarget(void);
// 回家优先用雷达定向，超时按安全区固定航向转向，再由视觉精定位。
void Task_FindHome(void);
// 处理 CAM 搬车复位、发车前选区和发车后的动作分发。
void Task_Main(void);

/* ==================== 蓝牙通信 ==================== */
// 按定时节拍发送蓝牙遥测数据。
void Task_BLE_Tx(void);
// 在主循环执行串口接收层识别出的蓝牙命令。
void Task_BLE_Rx(void);

/* ==================== 传感器与调试 ==================== */
// 读取传感器、通知主任务 CAM 复位值并更新目标坐标。
void Task_Sensor(void);
// 按十毫秒节拍用安全区纵坐标调试前后方向 PID。
void Task_Test(void);

#endif
