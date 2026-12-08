#include <stdint.h>
#include <stdio.h>

typedef struct
{
    void *Instance;
} TIM_HandleTypeDef;

static uint8_t tim1_instance;
static uint8_t tim6_instance;
static uint8_t other_instance;

/* 测试中的任务定时器和已停用舵机定时器实例。 */
#define TIM1 ((void *)&tim1_instance)
#define TIM6 ((void *)&tim6_instance)

TIM_HandleTypeDef htim1 = {TIM1};
TIM_HandleTypeDef htim6 = {TIM6};

static uint32_t task_timer_call_count;
/**
 * @brief 记录任务定时器分发次数。
 * @param 无。
 * @return 无。
 */
void Task_Timer(void)
{
    /* 记录定时器分发次数。 */
    task_timer_call_count++;
}

/* 使用测试定时器类型替代硬件头文件。 */
#define __MY_TIMER_H
#define __TIM_H__

#include "../Code/My_Timer.c"

/**
 * @brief 验证只保留 TIM1 任务分发，TIM6 不再参与舵机控制。
 * @param 无。
 * @return 成功返回零，失败返回一。
 */
int main(void)
{
    TIM_HandleTypeDef other_timer = {&other_instance};

    /* 停用的 TIM6 不得触发任务分发。 */
    HAL_TIM_PeriodElapsedCallback(&htim6);
    if (task_timer_call_count != 0U)
    {
        printf("TIM6 servo callback dispatch failed\n");
        return 1;
    }

    /* TIM1 仍然每次分发一次任务。 */
    HAL_TIM_PeriodElapsedCallback(&htim1);
    if (task_timer_call_count != 1U)
    {
        printf("TIM1 task callback dispatch failed\n");
        return 1;
    }

    /* 其他定时器不得触发任务分发。 */
    HAL_TIM_PeriodElapsedCallback(&other_timer);
    if (task_timer_call_count != 1U)
    {
        printf("unexpected timer callback dispatch\n");
        return 1;
    }

    printf("ok\n");
    return 0;
}
