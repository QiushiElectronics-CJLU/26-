#include <stdint.h>
#include <stdio.h>
#include "../Code/Motor.h"

static TIM_TypeDef tim1_instance;
static TIM_TypeDef tim2_instance;
static TIM_TypeDef tim3_instance;
static TIM_TypeDef tim8_instance;
static TIM_TypeDef tim9_instance;
static TIM_TypeDef tim12_instance;

TIM_HandleTypeDef htim1 = {&tim1_instance};
TIM_HandleTypeDef htim2 = {&tim2_instance};
TIM_HandleTypeDef htim3 = {&tim3_instance};
TIM_HandleTypeDef htim8 = {&tim8_instance};
TIM_HandleTypeDef htim9 = {&tim9_instance};
TIM_HandleTypeDef htim12 = {&tim12_instance};

uint32_t HAL_GetTick(void)
{
    return 0U;
}

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t channel)
{
    (void)htim;
    (void)channel;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_Encoder_Start(TIM_HandleTypeDef *htim, uint32_t channels)
{
    (void)htim;
    (void)channels;
    return HAL_OK;
}

static int expect_u8(uint8_t actual, uint8_t expected, const char *name)
{
    if (actual != expected)
    {
        printf("%s: %u != %u\n", name, actual, expected);
        return 1;
    }
    return 0;
}

int main(void)
{
    const Motor_HardwareMap_t *map;
    Motor_t motor1;
    uint8_t index;
    int failures = 0;

    map = Motor_GetHardwareMap(1U);
    failures += expect_u8(map->pwm_a_id, MOTOR_PWM_TIM12_CH1, "m1 pwm a");
    failures += expect_u8(map->pwm_b_id, MOTOR_PWM_TIM12_CH2, "m1 pwm b");
    failures += expect_u8(map->encoder_id, MOTOR_ENCODER_TIM3, "m1 encoder");

    map = Motor_GetHardwareMap(2U);
    failures += expect_u8(map->pwm_a_id, MOTOR_PWM_TIM9_CH1, "m2 pwm a");
    failures += expect_u8(map->pwm_b_id, MOTOR_PWM_TIM9_CH2, "m2 pwm b");
    failures += expect_u8(map->encoder_id, MOTOR_ENCODER_TIM2, "m2 encoder");

    map = Motor_GetHardwareMap(3U);
    failures += expect_u8(map->pwm_a_id, MOTOR_PWM_TIM8_CH3, "m3 pwm a");
    failures += expect_u8(map->pwm_b_id, MOTOR_PWM_TIM8_CH4, "m3 pwm b");
    failures += expect_u8(map->encoder_id, MOTOR_ENCODER_TIM1, "m3 encoder");

    map = Motor_GetHardwareMap(4U);
    if (map != NULL)
    {
        printf("m4 map should be null\n");
        failures++;
    }

    if (Motor_LimitTargetRpm(6000) != MOTOR_MAX_RPM)
    {
        failures++;
    }
    if (Motor_LimitTargetRpm(-6000) != -(int16_t)MOTOR_MAX_RPM)
    {
        failures++;
    }

    /* 电机1反向安装时，正 PWM 应输出到 TIM12_CH2。 */
    Motor_Init(&motor1, 1U, 1U, 0U, 0U);
    Motor_SetPwm(&motor1, 200);
    if ((motor1.mode != MOTOR_MODE_PWM) ||
        (tim12_instance.CCR1 != 0U) ||
        (tim12_instance.CCR2 != 200U))
    {
        printf("motor1 pwm test failed\n");
        failures++;
    }

    /* 速度控制周期不得覆盖开环 PWM 输出。 */
    for (index = 0U; index < MOTOR_CONTROL_INTERVAL_MS; index++)
    {
        Motor_ControlAll_1ms();
    }
    if ((tim12_instance.CCR1 != 0U) || (tim12_instance.CCR2 != 200U))
    {
        printf("open-loop pwm was overwritten\n");
        failures++;
    }

    printf(failures == 0 ? "ok\n" : "fail\n");
    return failures != 0;
}
