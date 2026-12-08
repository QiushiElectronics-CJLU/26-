/* 通过真实 X_V2 组帧检查 M370 上层接口，串口由主机测试替代。 */
#define main X_V2_UartTestMain /* 复用串口测试环境，保留本文件入口。 */
#include "x_v2_uart_test.c"
#undef main
#include <math.h>
#include "../Code/motor_m370_data.c"
#include "../Code/motor_m370.c"

/* 检查失败时输出行号，避免主机断言弹出窗口。 */
#define CHECK(value) do { if (!(value)) { printf("FAIL line %d: %s\n", __LINE__, #value); return 1; } } while (0)

/**
 * @brief 验证 M370 初始化、运动报文、边界与失败状态
 * @param 无
 * @return 成功为零，失败为一
 */
int main(void)
{
    MotorM370_t motor;
    MotorM370_Config_t config = MotorM370_DefaultConfig;
    const uint8_t torque[] = {2, 0xF5, 1, 3, 0xE8, 2, 0x58, 0, 0x6B};
    const uint8_t speed[] = {2, 0xF6, 1, 3, 0xE8, 0, 0x7B, 0, 0x6B};
    const uint8_t angle[] = {2, 0xFD, 1, 3, 0xE8, 3, 0xE8, 3, 0xE8, 0, 0, 3, 0x84, 1, 0, 0x6B};

    /* 初始化只建立对象，不发送使能或运动命令。 */
    packet_length = 0U;
    CHECK(MotorM370_Init(&motor, 2U, 0U) == 1U);
    CHECK(packet_length == 0U && motor.mode == MOTOR_M370_MODE_STOP);
    CHECK(motor.config.acc == 1000U && motor.config.pos_speed_rpm == 100.0f);
    CHECK(MotorM370_Init(NULL, 1U, 0U) == 0U);
    CHECK(MotorM370_Init(&motor, 0U, 0U) == 0U);

    /* 验证带符号力矩和速度的方向、单位以及命令长度。 */
    CHECK(MotorM370_SetTorque(&motor, -600) == 1U);
    CHECK(packet_length == sizeof(torque) && memcmp(packet, torque, sizeof(torque)) == 0);
    CHECK(MotorM370_SetSpeed(&motor, -12.3f) == 1U);
    CHECK(packet_length == sizeof(speed) && memcmp(packet, speed, sizeof(speed)) == 0);
    CHECK(MotorM370_SetSpeed(&motor, 9000.0f) == 1U);
    CHECK(motor.target_speed_rpm == 3000.0f && packet[5] == 0x75 && packet[6] == 0x30);
    CHECK(MotorM370_SetTorque(&motor, INT16_MIN) == 1U);
    CHECK(motor.target_current_ma == -3000 && packet[5] == 0x0B && packet[6] == 0xB8);

    /* 绝对模式为一，相对当前实时位置模式为二。 */
    CHECK(MotorM370_SetAbsAngle(&motor, -90.0f) == 1U);
    CHECK(packet_length == sizeof(angle) && memcmp(packet, angle, sizeof(angle)) == 0);
    CHECK(MotorM370_SetRelAngle(&motor, 2.0f) == 1U);
    CHECK(packet[2] == 0U && packet[12] == 20U && packet[13] == 2U);

    /* 多次小数换算不得造成二次截断，报文应与一次编码一致。 */
    for (uint16_t i = 1U; i < 30000U; i++)
    {
        float value = (float)i / 10.0f;
        uint16_t expected = (uint16_t)(value * 10.0f);
        CHECK(MotorM370_SetSpeed(&motor, value) == 1U);
        CHECK((((uint16_t)packet[5] << 8) | packet[6]) == expected);
        CHECK(MotorM370_SetAbsAngle(&motor, value) == 1U);
        CHECK((((uint16_t)packet[11] << 8) | packet[12]) == expected);
    }
    CHECK(MotorM370_SetAbsAngle(&motor, MOTOR_M370_MAX_ANGLE_DEG) == 1U);
    CHECK(packet[9] == 0xFF && packet[10] == 0xFF && packet[11] == 0xFF && packet[12] == 0U);
    CHECK(MotorM370_SetAbsAngle(&motor, 1.0e30f) == 0U);
    CHECK(MotorM370_SetSpeed(&motor, NAN) == 0U);
    CHECK(MotorM370_SetAbsAngle(&motor, INFINITY) == 0U);

    /* 安装方向反转适用于三种运动方式。 */
    CHECK(MotorM370_Init(&motor, 2U, 1U) == 1U);
    CHECK(MotorM370_SetSpeed(&motor, -10.0f) == 1U && packet[2] == 0U);
    CHECK(MotorM370_SetTorque(&motor, 100) == 1U && packet[2] == 1U);
    CHECK(MotorM370_SetAbsAngle(&motor, 90.0f) == 1U && packet[2] == 1U);

    /* 发送失败不会把未发送的目标记录为成功目标。 */
    send_failure = 1U;
    CHECK(MotorM370_SetSpeed(&motor, 10.0f) == 0U);
    CHECK(motor.mode == MOTOR_M370_MODE_POSITION && motor.target_angle_deg == 90.0f);
    CHECK(MotorM370_Stop(&motor) == 0U && motor.mode == MOTOR_M370_MODE_POSITION);
    send_failure = 0U;
    CHECK(MotorM370_Stop(&motor) == 1U && motor.mode == MOTOR_M370_MODE_STOP);
    CHECK(packet[1] == 0xFE && packet[3] == 0U);
    CHECK(MotorM370_Enable(&motor) == 1U && packet[3] == 1U);
    CHECK(MotorM370_Disable(&motor) == 1U && packet[3] == 0U);

    /* 自定义参数必须有效，同步运动提供独立触发。 */
    config.addr = 3U;
    config.sync = 1U;
    CHECK(MotorM370_InitWithConfig(&motor, &config) == 1U);
    CHECK(MotorM370_SetSpeed(&motor, 10.0f) == 1U && packet[7] == 1U);
    CHECK(MotorM370_SyncStart(&motor) == 1U && packet[1] == 0xFF);
    config.pos_speed_rpm = NAN;
    CHECK(MotorM370_InitWithConfig(&motor, &config) == 0U);
    CHECK(MotorM370_SetTorque(NULL, 100) == 0U);
    puts("Motor M370 tests passed");
    return 0;
}
