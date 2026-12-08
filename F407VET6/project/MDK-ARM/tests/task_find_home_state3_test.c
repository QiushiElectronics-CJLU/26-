#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct
{
    uint8_t unused;
} UART_HandleTypeDef;

UART_HandleTypeDef huart1;
static int16_t motor_speed[3];
static uint8_t red_safe_zone_flag;

uint8_t Uart_GetRxFlag(UART_HandleTypeDef *huart)
{
    (void)huart;
    return 0U;
}

volatile char *Uart_GetRxPacket(UART_HandleTypeDef *huart)
{
    static char packet[1];
    (void)huart;
    return packet;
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
    /* 当前测试仅关注回家流程，忽略舵机输出。 */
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
    /* 当前测试仅关注回家流程，忽略舵机输出。 */
    (void)servo;
    (void)angle_deg;
}

void IMU_M0_SetYawZero(void) {}
float IMU_M0_GetYaw(void)
{
    return 0.0f;
}

void Cam_ReadPositoion(void) {}
uint8_t Cam_Green_GetFlag(void) { return 0U; }
const uint16_t *Cam_Green_GetData(void)
{
    static uint16_t data[2];
    return data;
}
uint8_t Cam_RedSafeZone_GetFlag(void)
{
    uint8_t flag = red_safe_zone_flag;
    red_safe_zone_flag = 0U;
    return flag;
}
const uint16_t *Cam_RedSafeZone_GetData(void)
{
    static uint16_t data[2];
    return data;
}
uint8_t Cam_BlueSafeZone_GetFlag(void) { return 0U; }
const uint16_t *Cam_BlueSafeZone_GetData(void)
{
    static uint16_t data[2];
    return data;
}
uint8_t Cam_Orange_GetFlag(void) { return 0U; }
const uint16_t *Cam_Orange_GetData(void)
{
    static uint16_t data[2];
    return data;
}
uint8_t Cam_Black_GetFlag(void) { return 0U; }
const uint16_t *Cam_Black_GetData(void)
{
    static uint16_t data[2];
    return data;
}
uint8_t Cam_Blue_GetFlag(void) { return 0U; }
const uint16_t *Cam_Blue_GetData(void)
{
    static uint16_t data[2];
    return data;
}
uint8_t Cam_Judge_GetFlag(void) { return 0U; }
uint8_t Cam_Judge_GetData(void) { return 0U; }

uint8_t Task_Delay(uint32_t target_counter);

#define __TASK_H
#include "../Task/Task.c"

static uint8_t all_motors_stopped(void)
{
    return (uint8_t)((motor_speed[0] == 0) &&
                     (motor_speed[1] == 0) &&
                     (motor_speed[2] == 0));
}

static void reach_state_three(void)
{
    uint8_t index;

    mode_safe_angle = 1U;
    Task_FindHome();
    red_safe_zone_flag = 1U;
    Task_FindHome();

    target_x = CAM_SAFETY_X1;
    target_y = CAM_SAFETY_Y1;
    for (index = 0U; index < 10U; index++)
    {
        Task_FindHome();
    }
}

int main(void)
{
    reach_state_three();

    angle = 0.0f;
    target_x = 399U;
    Task_FindHome();
    Task_Motor();
    if ((motor_speed[0] != 55) || (motor_speed[1] != 55) ||
        (motor_speed[2] != 55))
    {
        puts("state 3 did not turn left toward -90 degrees");
        return 1;
    }
    if (safe_zone_side_flag != 1U)
    {
        puts("state 3 did not record the safety zone on the left");
        return 1;
    }

    angle = -90.0f;
    target_x = 401U;
    Task_FindHome();
    Task_Motor();
    if (all_motors_stopped() == 0U)
    {
        puts("state 3 did not stop at -90 degrees");
        return 1;
    }
    if (safe_zone_side_flag != 2U)
    {
        puts("state 3 did not update the safety zone to the right");
        return 1;
    }

    mode_safe_angle = 2U;
    angle = 0.0f;
    Task_FindHome();
    Task_Motor();
    if ((motor_speed[0] != -55) || (motor_speed[1] != -55) ||
        (motor_speed[2] != -55))
    {
        puts("state 3 did not turn right toward +90 degrees");
        return 1;
    }

    puts("ok");
    return 0;
}
