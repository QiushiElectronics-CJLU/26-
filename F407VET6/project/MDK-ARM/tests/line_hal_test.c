#include <stdint.h>
#include <stdio.h>

static uint8_t sensor_data[8];

/**
 * @brief 返回测试灰度通道数据
 * @param channel 灰度通道索引
 * @return 通道数字量
 */
uint8_t Gray_GetDigital(uint8_t channel)
{
    /* 为循迹模块提供预置的灰度数据。 */
    return (channel < 8U) ? sensor_data[channel] : 0U;
}

/**
 * @brief 返回测试偏航角
 * @param 无
 * @return 固定偏航角
 */
float IMU_M0_GetYaw(void)
{
    /* 直线循迹测试不需要角度变化。 */
    return 0.0f;
}

#define __GRAY_H
#define IMU_M0_H
#define __MY_UART_H

#include "../Code/Line.c"

/**
 * @brief 验证 HAL 接口下的 10ms 循迹调度和速度输出
 * @param 无
 * @return 成功返回 0，失败返回 1
 */
int main(void)
{
    uint8_t index;

    /* 模拟中心左侧单路黑线。 */
    sensor_data[3] = 1U;

    /* 累计 10 次 1ms 时基，触发一次循迹计算。 */
    for (index = 0U; index < 10U; index++)
    {
        Line_Timer();
    }
    Line();

    /* 校验一次性结果标志和左右轮目标速度。 */
    if ((Line_GetFlag() != 1U) || (Line_GetFlag() != 0U) ||
        (Line_GetSpeed(LINE_MOTOR_LEFT) != 75) ||
        (Line_GetSpeed(LINE_MOTOR_RIGHT) != 79))
    {
        printf("line HAL scheduling or speed output failed\n");
        return 1;
    }

    printf("ok\n");
    return 0;
}
