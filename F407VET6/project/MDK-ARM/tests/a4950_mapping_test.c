#include <stdint.h>
#include <stdio.h>
#include "../Code/A4950.h"
#include "tim.h"

static TIM_TypeDef tim1_instance;
static TIM_TypeDef tim2_instance;
static TIM_TypeDef tim3_instance;
static TIM_TypeDef tim4_instance;
static TIM_TypeDef tim8_instance;
static TIM_TypeDef tim9_instance;
static TIM_TypeDef tim12_instance;

TIM_HandleTypeDef htim1 = {.Instance = &tim1_instance};
TIM_HandleTypeDef htim2 = {.Instance = &tim2_instance};
TIM_HandleTypeDef htim3 = {.Instance = &tim3_instance};
TIM_HandleTypeDef htim4 = {.Instance = &tim4_instance};
TIM_HandleTypeDef htim8 = {.Instance = &tim8_instance};
TIM_HandleTypeDef htim9 = {.Instance = &tim9_instance};
TIM_HandleTypeDef htim12 = {.Instance = &tim12_instance};

static uint32_t pwm_start_count;
static uint32_t encoder_start_count;

uint32_t HAL_GetTick(void)
{
    return 0U;
}

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t channel)
{
    (void)htim;
    (void)channel;
    pwm_start_count++;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *htim, uint32_t channels)
{
    (void)htim;
    (void)channels;
    encoder_start_count++;
    return HAL_OK;
}

int main(void)
{
    int failures = 0;

    /* 三路电机应分别启动两路 PWM 和一路编码器。 */
    A4950_Init();
    if ((pwm_start_count != 6U) || (encoder_start_count != 3U))
    {
        printf("init count failed: pwm=%lu encoder=%lu\n",
               (unsigned long)pwm_start_count,
               (unsigned long)encoder_start_count);
        failures++;
    }

    /* 电机1：TIM12_CH1/CH2。 */
    A4950_SetPwm(1U, 200);
    if ((tim12_instance.CCR1 != 200U) || (tim12_instance.CCR2 != 0U))
    {
        printf("motor1 mapping failed\n");
        failures++;
    }

    /* 1 ms 速度任务不得覆盖手动设置的开环 PWM。 */
    A4950_SpeedControlTask(A4950_MOTOR_ALL);
    if ((tim12_instance.CCR1 != 200U) || (tim12_instance.CCR2 != 0U))
    {
        printf("manual pwm was overwritten\n");
        failures++;
    }

    /* 电机2：TIM9_CH1/CH2。 */
    A4950_SetPwm(2U, -300);
    if ((tim9_instance.CCR1 != 0U) || (tim9_instance.CCR2 != 300U))
    {
        printf("motor2 mapping failed\n");
        failures++;
    }

    /* 电机3：TIM8_CH3/CH4。 */
    A4950_SetPwm(3U, 400);
    if ((tim8_instance.CCR3 != 400U) || (tim8_instance.CCR4 != 0U))
    {
        printf("motor3 mapping failed\n");
        failures++;
    }

    printf((failures == 0) ? "ok\n" : "fail\n");
    return (failures == 0) ? 0 : 1;
}
