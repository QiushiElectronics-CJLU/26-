#include <stdint.h>
#include <stdio.h>

/* 使用模拟定时器替代硬件头文件。 */
#define __TIM_H__
/* 模拟四个 PWM 通道的数组索引。 */
#define TIM_CHANNEL_1 0U
#define TIM_CHANNEL_2 1U
#define TIM_CHANNEL_3 2U
#define TIM_CHANNEL_4 3U
/* HAL 成功状态。 */
#define HAL_OK 0U
/* 记录目标脉宽，模拟比较寄存器写入。 */
#define __HAL_TIM_SET_COMPARE(timer, channel, pulse) ((timer)->compare[channel] = (pulse))

typedef struct
{
    uint32_t compare[4];
    uint8_t started[4];
} TIM_HandleTypeDef;

TIM_HandleTypeDef htim4;

/**
 * @brief 模拟启动硬件 PWM 通道。
 * @param timer 模拟定时器。
 * @param channel PWM 通道。
 * @return HAL 成功状态。
 */
uint8_t HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{
    /* 记录通道启动次数，不模拟机械运动。 */
    timer->started[channel]++;
    return HAL_OK;
}

#include "../Code/Servo.c"

/**
 * @brief 验证旧脉宽范围、绝对角度换算和两路输出隔离。
 * @param 无。
 * @return 成功返回零，失败返回一。
 */
int main(void)
{
    /* 初始化两路舵机，验证零度及五十度对应旧驱动脉宽。 */
    Servo_Init(&Servo1, 0.0f);
    Servo_Init(&Servo2, 50.0f);
    if (htim4.started[0] != 1U || htim4.started[1] != 1U ||
        htim4.compare[0] != 1000U || htim4.compare[1] != 1278U)
    {
        puts("FAIL: legacy initialization pulse range");
        return 1;
    }

    /* 验证中位与最大角度直接更新目标，不影响另一路。 */
    Servo_SetAngle(&Servo2, 90.0f);
    if (htim4.compare[1] != 1500U || htim4.compare[0] != 1000U) return 1;
    Servo_SetAngle(&Servo2, 180.0f);
    if (htim4.compare[1] != 2000U) return 1;

    /* 重复设置十度保持绝对目标，不累加转角。 */
    Servo_SetAngle(&Servo2, 10.0f);
    Servo_SetAngle(&Servo2, 10.0f);
    if (htim4.compare[1] != 1056U || Servo2.pulse_us != 1056U) return 1;

    /* 角度与直接脉宽输入均限制在旧驱动范围内。 */
    Servo_SetAngle(&Servo2, -1.0f);
    if (htim4.compare[1] != 1000U) return 1;
    Servo_SetAngle(&Servo2, 181.0f);
    if (htim4.compare[1] != 2000U) return 1;
    Servo_SetPulseUs(&Servo2, 500U);
    if (htim4.compare[1] != 1000U) return 1;
    Servo_SetPulseUs(&Servo2, 2500U);
    if (htim4.compare[1] != 2000U) return 1;

    puts("ok: legacy pulses, absolute targets, limits and channel isolation");
    return 0;
}
