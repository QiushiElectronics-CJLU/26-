#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct { uint8_t unused; } UART_HandleTypeDef;
UART_HandleTypeDef huart1, huart6;
static char camera_packet[128];
static uint8_t camera_ready;
static uint8_t circle_ready;

/**
 * @brief 模拟读取并消费摄像头完整帧标志。
 * @param uart 串口对象。
 * @return 是否有完整帧。
 */
uint8_t Uart_GetRxFlag(UART_HandleTypeDef *uart)
{
    /* 仅摄像头串口提供测试帧。 */
    uint8_t ready = (uart == &huart6) ? camera_ready : 0U;
    if (uart == &huart6) camera_ready = 0U;
    return ready;
}
volatile char *Uart_GetRxPacket(UART_HandleTypeDef *uart) { (void)uart; return camera_packet; }
void Uart_Printf(UART_HandleTypeDef *uart, const char *format, ...) { (void)uart; (void)format; }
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
    /* 当前测试仅关注目标丢失，忽略舵机输出。 */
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
    /* 当前测试仅关注目标丢失，忽略舵机输出。 */
    (void)servo;
    (void)angle_deg;
}
void IMU_M0_SetYawZero(void) {}
float IMU_M0_GetYaw(void) { return 0.0f; }
void IMU_M0_SetTurnOneCircleBase(void) {}
uint8_t IMU_M0_IsTurnOneCircle(void) { uint8_t ready = circle_ready; circle_ready = 0U; return ready; }
uint8_t Task_Delay(uint32_t target_counter);
// 设置测试中真实电机任务使用的运动标志。
void Task_Motor_Flag(uint8_t dir_march_value, uint8_t dir_spin_value);

#define __MY_UART_H
#define __TASK_H
#define judge_flag camera_judge_flag
#include "../Code/Cam.c"
#undef judge_flag
#include "../Task/Task.c"

/**
 * @brief 将完整测试帧送入真实摄像头解析和传感器任务。
 * @param frame 摄像头测试帧。
 * @return 无。
 */
static void send_frame(const char *frame)
{
    /* 模拟摄像头串口接收后执行一次传感器任务。 */
    snprintf(camera_packet, sizeof(camera_packet), "%s", frame);
    camera_ready = 1U;
    sensor_timer_flag = 1U;
    Task_Sensor();
}

/**
 * @brief 验证目标消失后退出接近状态并启动搜索。
 * @param colour 当前目标颜色。
 * @param search_state 丢失后应返回的搜索状态。
 * @return 1 表示通过，2 表示失败。
 */
static uint8_t check_loss(uint8_t colour, uint8_t search_state)
{
    uint8_t index;
    uint16_t valid_x = target_x;
    uint16_t valid_y = target_y;
    /* 接近中的目标必须保持非零旧坐标。 */
    if (test_flag2 != 20U || target_colour != colour || target_x == 0U) return 2U;
    sensor_timer_flag = 1U;
    Task_Sensor();
    if (target_x == 0U || target_colour != colour) return 2U;

    /* 不完整帧不能被当作目标丢失。 */
    send_frame("0,0");
    if (target_x == 0U) return 2U;

    /* 连续丢失未满25次时保持接近状态，恢复目标后必须清零计数。 */
    send_frame("0,0,0,0,0,0,0,0,0,0,0");
    for (index = 0U; index < 24U; index++)
    {
        Task_FineTarget();
        if (test_flag2 != 20U || target_colour != colour || dir_spin_flag != 0U || dir_march_flag != 0U) return 2U;
    }
    target_x = valid_x;
    target_y = valid_y;
    Task_FineTarget();
    if (test_flag2 != 20U || target_colour != colour) return 2U;

    /* 恢复后重新累计，第25次丢失才清除目标并启动搜索。 */
    send_frame("0,0,0,0,0,0,0,0,0,0,0");
    for (index = 0U; index < 24U; index++)
    {
        Task_FineTarget();
        if (test_flag2 != 20U || target_colour != colour) return 2U;
    }
    Task_FineTarget();
    if (target_x != 0U || target_y != 0U || target_colour != 0U ||
        target_kind != 0U || test_flag2 != search_state || dir_march_flag != 0U || dir_spin_flag != 3U) return 2U;
    return 1U;
}

/**
 * @brief 回归验证绿、橙、黑目标丢失与后续重新识别。
 * @param 无。
 * @return 0 表示测试通过，1 表示失败。
 */
int main(void)
{
    uint8_t index;
    /* 首次绿色目标丢失后重新搜索。 */
    Task_FineTarget();
    send_frame("0,0,100,200,0,0,0,0,0,0,0");
    Task_FineTarget();
    if (check_loss(3U, 1U) != 1U) { puts("FAIL: initial green target loss"); return 1; }

    /* 首次绿色流程完成前必须忽略橙色并重新识别绿色。 */
    send_frame("0,0,0,0,0,0,100,200,0,0,0");
    Task_FineTarget();
    if (test_flag2 != 1U || target_colour != 0U) { puts("FAIL: initial search selected orange"); return 1; }
    send_frame("0,0,400,450,0,0,0,0,0,0,0");
    Task_FineTarget();
    if (test_flag2 != 20U || target_colour != 3U) { puts("FAIL: reacquire initial green"); return 1; }

    /* 通过实际判断流程完成首次绿色，再进入常规搜索。 */
    Task_FineTarget();
    for (index = 0U; index < 10U; index++)
    {
        send_frame("0,0,400,450,0,0,0,0,0,0,11");
        Task_FineTarget();
    }
    if (test_flag2 != 100U) { puts("FAIL: complete initial green"); return 1; }
    Task_FineTarget();
    Task_FineTarget();
    if (test_flag2 != 10U) { puts("FAIL: normal search after green"); return 1; }

    /* 第一圈橙色目标丢失后重新搜索。 */
    send_frame("0,0,0,0,0,0,100,200,0,0,0");
    Task_FineTarget();
    send_frame("0,0,0,0,0,0,120,220,0,0,0");
    if (target_x != 120U || target_y != 220U) { puts("FAIL: valid coordinate update"); return 1; }
    if (check_loss(1U, 10U) != 1U) { puts("FAIL: orange target loss"); return 1; }

    /* 第二圈黑色目标丢失后重新搜索。 */
    circle_ready = 1U;
    Task_FineTarget();
    send_frame("0,0,0,0,100,200,0,0,0,0,0");
    Task_FineTarget();
    if (check_loss(2U, 10U) != 1U) { puts("FAIL: black target loss"); return 1; }

    /* 常规第三圈绿色丢失后应返回常规搜索。 */
    circle_ready = 1U;
    Task_FineTarget();
    circle_ready = 1U;
    Task_FineTarget();
    send_frame("0,0,100,200,0,0,0,0,0,0,0");
    Task_FineTarget();
    if (check_loss(3U, 10U) != 1U) { puts("FAIL: normal green target loss"); return 1; }

    /* 丢失后仍能重新选择新目标。 */
    send_frame("0,0,0,0,0,0,400,310,0,0,0");
    Task_FineTarget();
    if (test_flag2 != 20U || target_colour != 1U) { puts("FAIL: reacquire target"); return 1; }
    puts("PASS: green/orange/black loss, valid updates, missing/malformed frames, reacquisition");
    return 0;
}
