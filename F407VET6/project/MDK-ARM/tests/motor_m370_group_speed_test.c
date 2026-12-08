/* 检查三电机速度命令的完整报文及异常处理。 */
#define main X_V2_TestEntry /* 复用主机串口环境，保留当前测试入口。 */
#include "x_v2_uart_test.c"
#undef main
#include <math.h>
#include "../Code/motor_m370_data.c"

/* 失败时报告表达式及行号。 */
#define CHECK(value) do { if (!(value)) { printf("FAIL line %d: %s\n", __LINE__, #value); return 1; } } while (0)

/**
 * @brief 验证三个速度通过一次串口调用发送
 * @param 无
 * @return 成功为零，失败为一
 */
int main(void)
{
    const uint8_t expected[] =
    {
        0x00, 0xAA, 0x00, 0x20,
        0x01, 0xF6, 0x00, 0x00, 0x64, 0x03, 0xE8, 0x00, 0x6B,
        0x02, 0xF6, 0x01, 0x01, 0x2C, 0x00, 0x7B, 0x00, 0x6B,
        0x03, 0xF6, 0x00, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x6B,
        0x6B
    };

    /* 各电机使用自己的加速度和安装方向，整帧只发送一次。 */
    motor_m370_1.config.dir_reverse = 0U;
    motor_m370_2.config.dir_reverse = 0U;
    motor_m370_3.config.dir_reverse = 0U;
    motor_m370_1.config.acc = 100U;
    motor_m370_2.config.acc = 300U;
    motor_m370_3.config.acc = 65535U;
    CHECK(MotorM370_SetSpeeds(100.0f, -12.3f, 0.0f) == 1U);
    CHECK(send_count == 1U && packet_length == sizeof(expected));
    CHECK(memcmp(packet, expected, sizeof(expected)) == 0);
    CHECK(MMCL_count == 0U);
    CHECK(motor_m370_1.mode == MOTOR_M370_MODE_SPEED);
    CHECK(motor_m370_2.target_speed_rpm == -12.3f);

    /* 限幅和方向反转与单电机速度接口一致，忽略单机缓存标志。 */
    motor_m370_2.config.dir_reverse = 1U;
    motor_m370_2.config.sync = 1U;
    CHECK(MotorM370_SetSpeeds(9000.0f, -9000.0f, 1.29f) == 1U);
    CHECK(send_count == 2U && packet[15] == 0U && packet[20] == 0U);
    CHECK(packet[9] == 0x75 && packet[10] == 0x30);
    CHECK(motor_m370_1.target_speed_rpm == 3000.0f);
    CHECK(motor_m370_2.target_speed_rpm == -3000.0f);
    CHECK(motor_m370_3.target_speed_rpm == 1.2f);

    /* 非有限输入、无效地址或重复地址必须拒绝整批发送。 */
    CHECK(MotorM370_SetSpeeds(NAN, 1.0f, 2.0f) == 0U);
    CHECK(MotorM370_SetSpeeds(1.0f, INFINITY, 2.0f) == 0U);
    CHECK(MotorM370_SetSpeeds(1.0f, 2.0f, -INFINITY) == 0U);
    CHECK(send_count == 2U && MMCL_count == 0U);
    motor_m370_3.config.addr = 0U;
    CHECK(MotorM370_SetSpeeds(1.0f, 2.0f, 3.0f) == 0U);
    motor_m370_3.config.addr = 2U;
    CHECK(MotorM370_SetSpeeds(1.0f, 2.0f, 3.0f) == 0U);
    motor_m370_3.config.addr = 3U;

    /* 外部多电机命令尚未发送时，不覆盖其缓存内容。 */
    MMCL_count = 1U;
    MMCL_cmd[0] = 0x55U;
    CHECK(MotorM370_SetSpeeds(1.0f, 2.0f, 3.0f) == 0U);
    CHECK(MMCL_count == 1U && MMCL_cmd[0] == 0x55U && send_count == 2U);
    MMCL_count = 0U;

    /* 发送失败时保留全部历史目标，同时释放本批组帧缓存。 */
    send_failure = 1U;
    CHECK(MotorM370_SetSpeeds(10.0f, 20.0f, 30.0f) == 0U);
    CHECK(motor_m370_1.target_speed_rpm == 3000.0f);
    CHECK(motor_m370_2.target_speed_rpm == -3000.0f);
    CHECK(motor_m370_3.target_speed_rpm == 1.2f && MMCL_count == 0U);
    send_failure = 0U;
    CHECK(MotorM370_SetSpeeds(10.0f, 20.0f, 30.0f) == 1U);
    CHECK(motor_m370_1.target_speed_rpm == 10.0f);
    CHECK(motor_m370_2.target_speed_rpm == 20.0f);
    CHECK(motor_m370_3.target_speed_rpm == 30.0f);
    puts("Three-motor speed frame tests passed");
    return 0;
}
