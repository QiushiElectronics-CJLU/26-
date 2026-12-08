#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* 屏蔽硬件头文件，使用记录输出的定时器替身。 */
#define __TIM_H__
#define __TASK_H
/* 测试中四个 PWM 通道的索引。 */
#define TIM_CHANNEL_1 0U
#define TIM_CHANNEL_2 1U
#define TIM_CHANNEL_3 2U
#define TIM_CHANNEL_4 3U
/* HAL 成功状态。 */
#define HAL_OK 0U
/* 将比较寄存器写入保存到测试数组。 */
#define __HAL_TIM_SET_COMPARE(timer, channel, pulse) ((timer)->compare[channel] = (pulse))

typedef struct
{
    uint32_t compare[4];
    uint8_t started[4];
} TIM_HandleTypeDef;
typedef struct { uint8_t unused; } UART_HandleTypeDef;
TIM_HandleTypeDef htim4;
UART_HandleTypeDef huart1;
static char command[32];
static uint8_t command_ready;

// 声明未执行的任务依赖，由整程序优化移除对应函数。
void HAL_Delay(uint32_t delay);
float IMU_M0_GetYaw(void);
void IMU_M0_SetTurnOneCircleBase(void);
uint8_t IMU_M0_IsTurnOneCircle(void);
void IMU_M0_SetYawZero(void);
void Uart_Printf(UART_HandleTypeDef *uart, const char *format, ...);
uint8_t Uart_GetRxFlag(UART_HandleTypeDef *uart);
volatile char *Uart_GetRxPacket(UART_HandleTypeDef *uart);
uint8_t Task_Delay(uint32_t target_counter);
void Task_Motor_Flag(uint8_t march, uint8_t spin);
void Task_Servo_Init(void);

/**
 * @brief 模拟串口读取完整命令标志。
 * @param uart 串口对象。
 * @return 当前测试命令是否准备完成。
 */
uint8_t Uart_GetRxFlag(UART_HandleTypeDef *uart)
{
    uint8_t ready;
    /* 消费命令标志，与真实串口接收行为一致。 */
    (void)uart;
    ready = command_ready;
    command_ready = 0U;
    return ready;
}

/**
 * @brief 提供可由真实蓝牙命令解析器处理的缓冲区。
 * @param uart 串口对象。
 * @return 命令缓冲区。
 */
volatile char *Uart_GetRxPacket(UART_HandleTypeDef *uart)
{
    /* 返回测试命令，由 strtok 原地解析。 */
    (void)uart;
    return command;
}

/**
 * @brief 模拟蓝牙解析器中未使用的航向归零接口。
 * @param 无。
 * @return 无。
 */
void IMU_M0_SetYawZero(void)
{
    /* 当前测试不修改航向。 */
}

/**
 * @brief 记录硬件 PWM 启动通道。
 * @param timer 定时器替身。
 * @param channel PWM 通道。
 * @return HAL 成功状态。
 */
uint8_t HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{
    /* 记录各路启动次数。 */
    timer->started[channel]++;
    return HAL_OK;
}

/* 将真实舵机实现接入模拟比较寄存器。 */
#include "../Code/Servo.c"
#include "../Task/Task.c"

/**
 * @brief 验证机械臂两路初始化、开关闸和空闲保持。
 * @param 无。
 * @return 成功返回零，失败返回一。
 */
int main(void)
{
    /* 初始化仅启动新一号、二号，保持原开闸角度。 */
    Task_Servo_Init();
    if (htim4.started[0] != 1U || htim4.started[1] != 1U ||
        htim4.started[2] != 0U || htim4.started[3] != 0U ||
        htim4.compare[0] != 1000U || htim4.compare[1] != 1278U)
    {
        puts("arm initialization failed");
        return 1;
    }

    /* 关闸输出当前配置的六十五度和零度，消费动作标志。 */
    strcpy(command, "key,close");
    command_ready = 1U;
    Task_BLE_Rx();
    Task_Servo_Arm();
    if (htim4.compare[0] != 1361U || htim4.compare[1] != 1000U || task_servo_arm_flag != 0U)
    {
        puts("arm close failed");
        return 1;
    }

    /* 空闲执行不得改变已输出的关闸位置。 */
    Task_Servo_Arm();
    if (htim4.compare[0] != 1361U || htim4.compare[1] != 1000U)
    {
        puts("idle position changed");
        return 1;
    }

    /* 开闸恢复当前配置的零度和五十度，仅使用前两个 PWM 通道。 */
    strcpy(command, "key,open");
    command_ready = 1U;
    Task_BLE_Rx();
    Task_Servo_Arm();
    if (htim4.compare[0] != 1000U || htim4.compare[1] != 1278U ||
        htim4.compare[2] != 0U || htim4.compare[3] != 0U || task_servo_arm_flag != 0U)
    {
        puts("arm open failed");
        return 1;
    }
    /* 已移除的摄像头滑条命令不得控制机械臂。 */
    strcpy(command, "slider,servo,90");
    command_ready = 1U;
    Task_BLE_Rx();
    if (htim4.compare[0] != 1000U || htim4.compare[1] != 1278U)
    {
        puts("removed camera command changed arm position");
        return 1;
    }
    puts("ok: arm initialization, close, idle, open and removed camera command");
    return 0;
}
