# 蓝牙航向参考回归：运行真实蓝牙分发函数和 HWT101 解析器，硬件接口由主机替身记录。
$ErrorActionPreference = 'Stop'
$moduleRoot = Split-Path -Parent $PSScriptRoot
$taskSource = Get-Content -LiteralPath (Join-Path $moduleRoot 'Task/Task.c') -Raw -Encoding UTF8
$bleFunction = [regex]::Match($taskSource, '(?s)void Task_BLE_Rx\(void\)\s*\{.*?(?=/\*\*\s*\r?\n)').Value
if (-not $bleFunction) { throw '未找到 Task_BLE_Rx' }
$hwtPath = (Join-Path $moduleRoot 'Code/HWT101.c').Replace('\', '/')
$harness = @"
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
typedef struct { uint8_t id; } UART_HandleTypeDef;
static UART_HandleTypeDef huart1, huart5;
static uint32_t irq_mask;
static uint8_t rx_flag, motor_emergency_stop_flag, task_motor_flag;
static uint8_t task_start_flag, mode_safe_angle, task_servo_arm_flag;
static unsigned motion_count, stop_count, free_count, tx_count;
static char rx_packet[100];
static float angle;
/* 模拟 STM32 中断屏蔽状态和串口包容量。 */
#define __MY_UART_H
#define UART_RX_PACKET_SIZE 100U
#define __get_PRIMASK() irq_mask
#define __disable_irq() (irq_mask = 1U)
#define __enable_irq() (irq_mask = 0U)
#define __set_PRIMASK(value) (irq_mask = (value))
/* 保留旧函数编译所需速度，仅用于验证旧命令不会触发输出。 */
#define SPEED_MANUAL_X 100.0f
#define SPEED_MANUAL_FORWARD 100.0f
#define SPEED_MANUAL_BACK 400.0f
#define SPEED_MANUAL_W 30.0f
/* 断言失败立即报告所在行。 */
#define BLE_YAW_CHECK(condition) do { if (!(condition)) { printf("FAIL line %d: %s\n", __LINE__, #condition); return 1; } } while (0)
/** @brief 模拟配置发送。 @param handle 串口。 @param data 数据。 @param length 长度。 @return 长度。 */
uint16_t Uart_SendData(UART_HandleTypeDef *handle, const uint8_t *data, uint16_t length)
{ (void)handle; (void)data; tx_count++; return length; }
/** @brief 模拟延时。 @param delay 毫秒。 @return 无。 */
void HAL_Delay(uint32_t delay) { (void)delay; }
/** @brief 消费接收标志。 @param handle 串口。 @return 原标志。 */
static uint8_t Uart_GetRxFlag(UART_HandleTypeDef *handle)
{ uint8_t flag = rx_flag; (void)handle; rx_flag = 0U; return flag; }
/** @brief 返回模拟接收缓冲。 @param handle 串口。 @return 缓冲地址。 */
static volatile char *Uart_GetRxPacket(UART_HandleTypeDef *handle) { (void)handle; return rx_packet; }
/** @brief 记录手动运动请求。 @param x 横向。 @param y 前向。 @param w 旋转。 @return 无。 */
static void Task_Motor_Flag(float x, float y, float w) { (void)x; (void)y; (void)w; motion_count++; }
/** @brief 记录立即停车。 @param x 电机一。 @param y 电机二。 @param z 电机三。 @return 无。 */
static void MotorM370_SetSpeeds(float x, float y, float z) { (void)x; (void)y; (void)z; stop_count++; }
/** @brief 记录解除堵转。 @param address 地址。 @return 无。 */
static void X_V2_Reset_Clog_Pro(uint8_t address) { if (address == 0U) free_count++; }
#include "$hwtPath"
$bleFunction
/** @brief 发送模拟蓝牙命令。 @param command 包内文本。 @return 无。 */
static void send_command(const char *command)
{ snprintf(rx_packet, sizeof(rx_packet), "%s", command); rx_flag = 1U; Task_BLE_Rx(); }
/** @brief 输入真实校验的角度帧。 @param raw 原始角度。 @return 无。 */
static void feed_yaw(int16_t raw)
{
    uint8_t frame[11] = {0x55U, 0x53U, 0U, 0U, 0U, 0U, 0U, 0U, 2U, 1U, 0U};
    unsigned byte_idx;
    /* 按低字节在前格式组帧并计算校验和。 */
    frame[6] = (uint8_t)raw; frame[7] = (uint8_t)((uint16_t)raw >> 8);
    for (byte_idx = 0U; byte_idx < 10U; byte_idx++) frame[10] += frame[byte_idx];
    for (byte_idx = 0U; byte_idx < 11U; byte_idx++) HWT101_ProcessByte(frame[byte_idx]);
}
/** @brief 验证参考角、环绕、旧命令和保留命令。 @param 无。 @return 零通过，一失败。 */
int main(void)
{
    const char *removed[] = {"zero", "for", "forward", "back", "left", "right", "zuo", "you", "zero_righe"};
    unsigned command_idx;
    /* 当前45度设为左侧负90度，后续真实转动仍应连续更新。 */
    feed_yaw(8192); send_command("key,zero_left,up");
    BLE_YAW_CHECK(fabsf(HWT101_GetYaw() + 90.0f) < 0.001f);
    BLE_YAW_CHECK(fabsf(angle + 90.0f) < 0.001f);
    BLE_YAW_CHECK(strcmp(rx_packet, "key,zero_left,up") == 0 && rx_flag == 0U);
    feed_yaw(16384);
    BLE_YAW_CHECK(fabsf(HWT101_GetYaw() + 45.0f) < 0.001f);
    /* 重设右侧参考后跨越原始角的正负边界。 */
    send_command("key,zero_right,up");
    BLE_YAW_CHECK(fabsf(HWT101_GetYaw() - 90.0f) < 0.001f);
    BLE_YAW_CHECK(fabsf(angle - 90.0f) < 0.001f);
    feed_yaw(-24576);
    BLE_YAW_CHECK(fabsf(HWT101_GetYaw() + 135.0f) < 0.001f);
    BLE_YAW_CHECK(HWT101_GetRawYaw() == -24576);
    /* 连续设置必须以当前传感器角为基准，不能累计旧偏移。 */
    send_command("key, zero_left"); send_command("key, zero_left");
    BLE_YAW_CHECK(fabsf(HWT101_GetYaw() + 90.0f) < 0.001f);
    feed_yaw(24576);
    BLE_YAW_CHECK(fabsf(HWT101_GetYaw() - 180.0f) < 0.001f);
    BLE_YAW_CHECK(tx_count == 0U);
    /* 错帧不得更新有效角度。 */
    HWT101_ProcessByte(0x55U); HWT101_ProcessByte(0x53U);
    for (command_idx = 0U; command_idx < 9U; command_idx++) HWT101_ProcessByte(0U);
    BLE_YAW_CHECK(fabsf(HWT101_GetYaw() - 180.0f) < 0.001f);
    /* 旧移动命令不得解除急停，也不得设置任务速度。 */
    motor_emergency_stop_flag = 1U;
    for (command_idx = 0U; command_idx < sizeof(removed) / sizeof(removed[0]); command_idx++)
    {
        char command[64]; snprintf(command, sizeof(command), "key,%s,up", removed[command_idx]);
        send_command(command);
        BLE_YAW_CHECK(motor_emergency_stop_flag == 1U && motion_count == 0U);
        BLE_YAW_CHECK(fabsf(HWT101_GetYaw() - 180.0f) < 0.001f);
    }
    /* 错标签、超过三个字段、缺字段及超长未终止包必须忽略。 */
    send_command("bad, zero_left,up"); send_command("key, zero_left, up, extra");
    send_command("key,,zero_left"); send_command("key,"); send_command("key zero_left, ");
    send_command(",key zero_left"); send_command("key, zero_left ignored");
    memset(rx_packet, 'a', sizeof(rx_packet)); rx_flag = 1U; Task_BLE_Rx();
    BLE_YAW_CHECK(fabsf(HWT101_GetYaw() - 180.0f) < 0.001f && irq_mask == 0U);
    /* 急停、启动、左右场地及执行器命令保持可用。 */
    send_command("key,stop,up"); BLE_YAW_CHECK(stop_count == 1U && motor_emergency_stop_flag == 1U);
    send_command("key,side_left,up"); BLE_YAW_CHECK(mode_safe_angle == 1U);
    send_command("key,start,up"); BLE_YAW_CHECK(task_start_flag == 1U && motor_emergency_stop_flag == 0U);
    send_command("key,side_right,up"); BLE_YAW_CHECK(mode_safe_angle == 2U);
    send_command("key,free,up"); BLE_YAW_CHECK(free_count == 1U);
    send_command("key,open,up"); BLE_YAW_CHECK(task_servo_arm_flag == 1U);
    send_command("key,close,up"); BLE_YAW_CHECK(task_servo_arm_flag == 2U);
    /* 第三字段不参与触发判断，两字段命令也继续兼容。 */
    send_command("key,zero_left,down"); BLE_YAW_CHECK(HWT101_GetYaw() == -90.0f);
    send_command("key,zero_right,anything"); BLE_YAW_CHECK(HWT101_GetYaw() == 90.0f);
    send_command("key,zero_left"); BLE_YAW_CHECK(HWT101_GetYaw() == -90.0f);
    /* 已屏蔽中断的调用方状态必须保留，非法目标角不得污染参考。 */
    irq_mask = 1U; send_command("key, zero_right");
    BLE_YAW_CHECK(irq_mask == 1U && HWT101_GetYaw() == 90.0f && irq_mask == 1U);
    HWT101_SetYaw(181.0f); HWT101_SetYaw(-181.0f); HWT101_SetYaw(NAN);
    BLE_YAW_CHECK(HWT101_GetYaw() == 90.0f && irq_mask == 1U);
    irq_mask = 0U;
    /* 原硬件归零流程应清除软件偏移。 */
    HWT101_SetYawZero(); feed_yaw(0);
    BLE_YAW_CHECK(HWT101_GetYaw() == 0.0f && tx_count == 3U);
    puts("PASS: BLE reference angles, wrap, repeat, invalid packets, removed commands, retained controls");
    return 0;
}
"@
$buildRoot = Join-Path ([IO.Path]::GetTempPath()) ('ble-yaw-test-' + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $buildRoot | Out-Null
$sourcePath = Join-Path $buildRoot 'test.c'
$binaryPath = Join-Path $buildRoot 'test.exe'
[IO.File]::WriteAllText($sourcePath, $harness, [Text.UTF8Encoding]::new($false))
& gcc -std=c99 -Wall -Wextra -Wno-unused-function $sourcePath -o $binaryPath
if ($LASTEXITCODE -ne 0) { throw '蓝牙航向测试编译失败' }
& $binaryPath
if ($LASTEXITCODE -ne 0) { throw '蓝牙航向测试失败' }
