#include <stdint.h>
#include <stdio.h>

typedef struct
{
    void *Instance;
} TIM_HandleTypeDef;

static uint8_t tim5_instance;
static uint8_t tim2_instance;

#define TIM5 ((void *)&tim5_instance)

TIM_HandleTypeDef htim5 = {TIM5};

static uint32_t task_timer_call_count;
static uint32_t a4950_control_call_count;
static uint8_t a4950_last_motor_id;

#define A4950_MOTOR_ALL 0U

/**
 * @brief 记录定时任务调用次数
 * @param 无
 * @return 无
 */
void Task_Timer(void)
{
    /* 记录任务分发次数，供断言校验。 */
    task_timer_call_count++;
}

/**
 * @brief 记录电机控制节拍调用次数
 * @param 无
 * @return 无
 */
void A4950_SpeedControlTask(uint8_t motor_id)
{
    /* 记录 A4950 控制次数和电机编号，供断言校验。 */
    a4950_control_call_count++;
    a4950_last_motor_id = motor_id;
}

#define __MY_TIMER_H
#define __TASK_H
#define __TIM_H__
#define __A4950_H

#include "../Code/My_Timer.c"

/**
 * @brief 验证 TIM5 更新回调仅分发一次电机控制和定时任务
 * @param 无
 * @return 成功返回 0，失败返回 1
 */
int main(void)
{
    TIM_HandleTypeDef other_timer = {(void *)&tim2_instance};

    /* TIM5 更新事件必须先后分发电机控制和定时任务。 */
    HAL_TIM_PeriodElapsedCallback(&htim5);
    if ((a4950_control_call_count != 1U) ||
        (a4950_last_motor_id != A4950_MOTOR_ALL) ||
        (task_timer_call_count != 1U))
    {
        printf("TIM5 callback dispatch failed: motor=%lu task=%lu\n",
               (unsigned long)a4950_control_call_count,
               (unsigned long)task_timer_call_count);
        return 1;
    }

    /* 非 TIM5 更新事件不得分发电机控制或定时任务。 */
    HAL_TIM_PeriodElapsedCallback(&other_timer);
    if ((a4950_control_call_count != 1U) || (task_timer_call_count != 1U))
    {
        printf("non-TIM5 callback was dispatched\n");
        return 1;
    }

    printf("ok\n");
    return 0;
}
