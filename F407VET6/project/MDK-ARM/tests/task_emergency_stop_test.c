#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct
{
    uint8_t unused;
} UART_HandleTypeDef;

UART_HandleTypeDef huart1;
static uint8_t uart_rx_flag;
static char uart_rx_packet[100];
static int16_t motor_speed[3];

uint8_t Uart_GetRxFlag(UART_HandleTypeDef *huart)
{
    (void)huart;
    return uart_rx_flag;
}

volatile char *Uart_GetRxPacket(UART_HandleTypeDef *huart)
{
    (void)huart;
    return uart_rx_packet;
}

void Uart_Printf(UART_HandleTypeDef *huart, const char *format, ...)
{
    (void)huart;
    (void)format;
}


/* 舵机任务测试替身，不访问硬件 PWM。 */
typedef struct { uint8_t unused; } Servo_t;
Servo_t Servo1, Servo2;
/**
 * @brief 模拟初始化舵机。
 * @param servo 舵机对象。
 * @param angle_deg 初始角度。
 * @return 无。
 */
void Servo_Init(Servo_t *servo, float angle_deg)
{
    /* 当前测试仅关注电机，忽略舵机输出。 */
    (void)servo;
    (void)angle_deg;
}
/**
 * @brief 模拟设置舵机角度。
 * @param servo 舵机对象。
 * @param angle_deg 目标角度。
 * @return 无。
 */
void Servo_SetAngle(Servo_t *servo, float angle_deg)
{
    /* 当前测试仅关注电机，忽略舵机输出。 */
    (void)servo;
    (void)angle_deg;
}

void IMU_M0_SetYawZero(void) {}
float IMU_M0_GetYaw(void)
{
    return 0.0f;
}

uint8_t Cam_Green_GetFlag(void)
{
    return 0U;
}

const uint16_t *Cam_Green_GetData(void)
{
    static uint16_t data[2];
    return data;
}

const uint16_t *Cam_Orange_GetData(void)
{
    static uint16_t data[2];
    return data;
}

const uint16_t *Cam_Black_GetData(void)
{
    static uint16_t data[2];
    return data;
}

void Cam_ReadPositoion(void) {}

uint8_t Task_Delay(uint32_t target_counter);

#define __TASK_H
#include "../Task/Task.c"

static void set_bluetooth_command(const char *command)
{
    (void)snprintf(uart_rx_packet, sizeof(uart_rx_packet), "%s", command);
    uart_rx_flag = 1U;
}

static uint8_t all_motors_stopped(void)
{
    return (uint8_t)((motor_speed[0] == 0) &&
                     (motor_speed[1] == 0) &&
                     (motor_speed[2] == 0));
}

int main(void)
{
    /* stop 必须在蓝牙处理当次立即停止三路电机。 */
    motor_speed[0] = 10;
    motor_speed[1] = -10;
    motor_speed[2] = 10;
    set_bluetooth_command("key, stop");
    Task_BLE_Rx();
    if (all_motors_stopped() == 0U)
    {
        puts("stop command did not immediately stop motors");
        return 1;
    }

    /* stop 后自动任务再次请求前进，三路电机仍必须保持停止。 */
    Task_Motor();

    dir_march_flag = 1U;
    dir_spin_flag = 0U;
    task_motor_flag = 1U;
    Task_Motor();
    if (all_motors_stopped() == 0U)
    {
        puts("automatic motion bypassed emergency stop");
        return 1;
    }

    /* 后续手动运动命令必须解除急停并执行对应的电机速度。 */
    set_bluetooth_command("key, forward");
    Task_BLE_Rx();
    Task_Motor();
    if ((motor_speed[0] != 0) || (motor_speed[1] != -65) ||
        (motor_speed[2] != 65))
    {
        puts("manual forward did not release emergency stop");
        return 1;
    }

    puts("ok");
    return 0;
}
