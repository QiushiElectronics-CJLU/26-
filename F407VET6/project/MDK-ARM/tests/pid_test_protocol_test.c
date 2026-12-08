#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "../Code/PID.h"
#include "../Task/pid_test.h"

typedef struct
{
    uint8_t id;
} UART_HandleTypeDef;

#define __TASK_H
#define __MY_UART_H
#define __get_PRIMASK() test_primask
#define __disable_irq() (test_primask = 1U)
#define __set_PRIMASK(value) (test_primask = (value))

static UART_HandleTypeDef huart1 = {1U};
static uint32_t test_primask;
static uint32_t tick_ms = 1234U;
static char test_tx_lines[8][256];
static uint8_t test_tx_count;

#define PID_TEST_CHECK(condition) \
    do { if (!(condition)) { printf("FAIL line %d: %s\n", __LINE__, #condition); return 1; } } while (0)

void Uart_Printf(UART_HandleTypeDef *huart, const char *format, ...)
{
    va_list args;
    (void)huart;
    if (test_tx_count >= (uint8_t)(sizeof(test_tx_lines) / sizeof(test_tx_lines[0]))) return;
    va_start(args, format);
    (void)vsnprintf(test_tx_lines[test_tx_count], sizeof(test_tx_lines[0]), format, args);
    va_end(args);
    test_tx_count++;
}

#include "../Code/PID.c"
#include "../Task/pid_test.c"

static void send_command(const char *command)
{
    while (*command != '\0')
    {
        PID_Test_Bluetooth_Rx((uint8_t)*command);
        command++;
    }
    PID_Test_Bluetooth_Rx('\r');
    PID_Test_Bluetooth_Rx('\n');
}

static uint8_t comma_count(const char *text)
{
    uint8_t count = 0U;
    while (*text != '\0')
    {
        if (*text == ',') count++;
        text++;
    }
    return count;
}

int main(void)
{
    float output;
    PID_t deadzone_pid = {0};

    /* 死区检查应接受死区内正负误差，并拒绝边界值和空指针。 */
    deadzone_pid.out_deadzone = 5.0f;
    deadzone_pid.error_current = 4.99f;
    PID_TEST_CHECK(PID_IsWithinDeadzone(&deadzone_pid) == 1U);
    deadzone_pid.error_current = -4.99f;
    PID_TEST_CHECK(PID_IsWithinDeadzone(&deadzone_pid) == 1U);
    deadzone_pid.error_current = 5.0f;
    PID_TEST_CHECK(PID_IsWithinDeadzone(&deadzone_pid) == 0U);
    PID_TEST_CHECK(PID_IsWithinDeadzone(0) == 0U);

    /* 接收参数与目标命令后，tick 使用私有 PID 实例计算输出。 */
    send_command("SET P:1.5 I:0 D:0");
    send_command("SETPOINT:30");
    send_command("STATUS");
    PID_Test_Bluetooth_Tx();
    PID_TEST_CHECK(test_tx_count == 2U);
    PID_TEST_CHECK(strstr(test_tx_lines[0], "# STATUS: Kp=1.5000 Ki=0.0000 Kd=0.0000 Setpoint=30.00") == test_tx_lines[0]);
    test_tx_count = 0U;
    output = PID_Test_Calculate(12.5f);
    PID_TEST_CHECK(fabsf(output - 26.25f) < 0.01f);

    /* 非法增益与越界目标必须忽略，不得覆盖有效配置。 */
    send_command("SET P:nan I:0 D:0");
    (void)PID_Test_Calculate(12.5f);
    send_command("SETPOINT:181");
    output = PID_Test_Calculate(12.5f);
    PID_TEST_CHECK(fabsf(output - 26.25f) < 0.01f);

    /* 包含嵌入 NUL 的命令必须整行拒绝，不能按前缀误应用参数。 */
    {
        const char malformed_prefix[] = "SET P:9 I:0 D:0";
        const char malformed_suffix[] = "garbage";
        uint16_t char_idx;
        for (char_idx = 0U; char_idx < sizeof(malformed_prefix) - 1U; char_idx++)
        {
            PID_Test_Bluetooth_Rx((uint8_t)malformed_prefix[char_idx]);
        }
        PID_Test_Bluetooth_Rx(0U);
        for (char_idx = 0U; char_idx < sizeof(malformed_suffix) - 1U; char_idx++)
        {
            PID_Test_Bluetooth_Rx((uint8_t)malformed_suffix[char_idx]);
        }
        PID_Test_Bluetooth_Rx('\n');
    }
    output = PID_Test_Calculate(12.5f);
    PID_TEST_CHECK(fabsf(output - 26.25f) < 0.01f);

    /* 安全区横坐标按像素差计算，误差超过 180 像素时也保留原方向。 */
    send_command("SETPOINT:30");
    output = PID_Test_Calculate(250.0f);
    PID_TEST_CHECK(fabsf(output + 330.0f) < 0.01f);

    /* STATUS 输出状态，手动发送 CSV 遥测。 */
    send_command("STATUS");
    (void)PID_Test_Calculate(250.0f);
    PID_Test_Bluetooth_Tx();
    PID_TEST_CHECK(test_tx_count == 2U);
    PID_TEST_CHECK(strstr(test_tx_lines[0], "# STATUS: Kp=1.5000") == test_tx_lines[0]);
    PID_TEST_CHECK(comma_count(test_tx_lines[1]) == 7U);
    PID_TEST_CHECK(strstr(test_tx_lines[1], "1234,30.00,250.00,-330.00,-220.00,1.5000,0.0000,0.0000") == test_tx_lines[1]);
    PID_TEST_CHECK(strstr(test_tx_lines[1], "\r\n") != NULL);

    puts("PASS: PID test receive, calculation, status, and CSV telemetry");
    return 0;
}
