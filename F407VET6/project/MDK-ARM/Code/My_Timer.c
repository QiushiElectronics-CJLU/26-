/**
 * @file    My_Timer.c
 * @brief   STM32F407 定时器中断任务分发
 */

#include "My_Timer.h"
#include "tim.h"
#include "Key.h"

// 执行各周期定时任务
extern void Task_Timer(void);

/**
 * @brief 处理 HAL 定时器周期回调
 * @param htim 触发更新事件的定时器句柄
 * @return 无
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    /* TIM1 负责 1ms 周期任务分发。 */
    if (htim->Instance == TIM1)
    {
        /* 向任务层分发定时事件，舵机由 TIM4 硬件 PWM 独立驱动。 */
        Task_Timer();
				Key_Tick();
    }
}

/**
 * @brief 初始化定时任务分发模块
 * @param 无
 * @return 无
 */
void My_Timer_Init(void)
{
    /* 定时器由主程序启动，本接口保留兼容。 */
}
