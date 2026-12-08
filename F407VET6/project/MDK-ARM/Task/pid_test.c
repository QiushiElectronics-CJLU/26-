/**
 * @file    pid_test.c
 * @brief   独立 PID 调试，处理 AI PID 文本命令并发送遥测。
 */
#include "pid_test.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "../Code/PID.h"
#include "../Code/My_Uart.h"
#include "Task.h"

/* 调试 PID 实例及 10 ms 控制状态，不与任务 PID 共享。 */
static PID_t pid_test_controller =
{
	.kp = 10.0f,
	.ki = 0.0f,
	.kd = 0.0f,
	.target = 250.0,
	.mode_p = PID_PMODE_ENABLE,
	.mode_i = PID_IMODE_NORMAL,
	.mode_d = PID_DMODE_NORMAL,
	.error_intmax = 5000.0f,
	.error_intmin = -5000.0f,
	.outmax = 1000.0f,
	.outmin = -1000.0f,
	.out_deadzone = 5.0f
};
static char pid_test_rx_build[64];
static uint16_t pid_test_rx_build_idx;
static uint8_t pid_test_rx_overflow_flag;
static volatile uint8_t pid_test_status_flag;

/* 蓝牙目标角的最小允许值，单位为度。 */
#define PID_TEST_TARGET_MIN (-180.0f)
/* 蓝牙目标角的最大允许值，单位为度。 */
#define PID_TEST_TARGET_MAX (180.0f)
/* 蓝牙下发增益的最大允许值。 */
#define PID_TEST_GAIN_MAX (10000.0f)
/**
 * @brief 从 USART1 字节流组装以换行结束的 AI PID 命令。
 * @param byte USART1 当前接收到的字节。
 * @return 无。
 */
void PID_Test_Bluetooth_Rx(uint8_t byte)
{
	uint16_t packet_idx;
	char command[sizeof(pid_test_rx_build)];
	char *command_start;
	float kp;
	float ki;
	float kd;
	float target;
	int consumed;
	char trailing;

	/* 忽略回车，换行完成命令；溢出后丢弃到下一行。 */
	if (byte == '\r')
	{
		return;
	}
	if (byte == '\n')
	{
		if ((pid_test_rx_overflow_flag == 0U) && (pid_test_rx_build_idx > 0U))
		{
			/* 完整命令复制到 NUL 终止缓冲区后直接解析。 */
			memcpy(command, pid_test_rx_build, pid_test_rx_build_idx + 1U);
			/* 清理外围空格后，严格校验并应用一条增益、目标或状态命令。 */
			if (pid_test_rx_build_idx > 0U)
			{
				command_start = command;
				while (*command_start == ' ' || *command_start == '\t')
				{
					command_start++;
				}
				packet_idx = (uint16_t)strlen(command_start);
				while (packet_idx > 0U &&
					   (command_start[packet_idx - 1U] == ' ' || command_start[packet_idx - 1U] == '\t'))
				{
					command_start[packet_idx - 1U] = '\0';
					packet_idx--;
				}

				if (strcmp(command_start, "STATUS") == 0)
				{
					pid_test_status_flag = 1U;
				}
				else
				{
					consumed = 0;
					if (sscanf(command_start, "SET P:%f I:%f D:%f%n%c",
							&kp, &ki, &kd, &consumed, &trailing) == 3 &&
						consumed > 0 && command_start[consumed] == '\0' &&
						isfinite(kp) != 0 && isfinite(ki) != 0 && isfinite(kd) != 0 &&
						kp >= 0.0f && kp <= PID_TEST_GAIN_MAX &&
						ki >= 0.0f && ki <= PID_TEST_GAIN_MAX &&
						kd >= 0.0f && kd <= PID_TEST_GAIN_MAX)
					{
						pid_test_controller.kp = kp;
						pid_test_controller.ki = ki;
						pid_test_controller.kd = kd;
						pid_test_controller.error_int = 0.0f;
						pid_test_controller.error_current = 0.0f;
						pid_test_controller.error_past = 0.0f;
						pid_test_controller.dif_out = 0.0f;
					}
					else
					{
						consumed = 0;
						if (sscanf(command_start, "SETPOINT:%f%n%c", &target, &consumed, &trailing) == 1 &&
							consumed > 0 && command_start[consumed] == '\0' &&
							isfinite(target) != 0 &&
							target >= PID_TEST_TARGET_MIN && target <= PID_TEST_TARGET_MAX)
						{
							pid_test_controller.target = target;
							pid_test_controller.error_int = 0.0f;
							pid_test_controller.error_current = 0.0f;
							pid_test_controller.error_past = 0.0f;
							pid_test_controller.dif_out = 0.0f;
						}
					}
				}
			}

		}
		pid_test_rx_build_idx = 0U;
		pid_test_rx_overflow_flag = 0U;
		pid_test_rx_build[0] = '\0';
		return;
	}
	if (((byte < 0x20U) && (byte != '\t')) || (byte > 0x7EU))
	{
		pid_test_rx_build_idx = 0U;
		pid_test_rx_overflow_flag = 1U;
		pid_test_rx_build[0] = '\0';
		return;
	}
	if (pid_test_rx_overflow_flag != 0U)
	{
		return;
	}

	/* 超长命令整行丢弃，保留缓冲区末尾的 NUL 空间。 */
	if (pid_test_rx_build_idx >= (sizeof(pid_test_rx_build) - 1U))
	{
		pid_test_rx_build_idx = 0U;
		pid_test_rx_overflow_flag = 1U;
		pid_test_rx_build[0] = '\0';
		return;
	}
	pid_test_rx_build[pid_test_rx_build_idx] = (char)byte;
	pid_test_rx_build_idx++;
	pid_test_rx_build[pid_test_rx_build_idx] = '\0';
}

/**
 * @brief 发送待回复状态及当前 AI PID CSV 遥测。
 * @param 无。
 * @return 无。
 */
void PID_Test_Bluetooth_Tx(void)
{
	uint32_t primask;
	uint32_t timestamp;
	uint8_t status_flag;
	PID_t controller;

	/* 原子取得发送快照并消费状态请求。 */
	primask = __get_PRIMASK();
	__disable_irq();
	status_flag = pid_test_status_flag;
	pid_test_status_flag = 0U;
	timestamp = Task_GetTickMs();
	controller = pid_test_controller;
	__set_PRIMASK(primask);

	/* STATUS 命令回复当前增益和目标角。 */
	if (status_flag != 0U)
	{
		Uart_Printf(&huart1, "# STATUS: Kp=%.4f Ki=%.4f Kd=%.4f Setpoint=%.2f\r\n",
					controller.kp, controller.ki, controller.kd, controller.target);
	}

	/* 输出 AI PID 通用八列遥测格式。 */
	Uart_Printf(&huart1, "%lu,%.2f,%.2f,%.2f,%.2f,%.4f,%.4f,%.4f\r\n",
				(unsigned long)timestamp, controller.target, controller.actual_current,
				controller.out, controller.error_current, controller.kp, controller.ki, controller.kd);
}

/**
 * @brief 按当前测量值更新私有 PID 并返回控制量。
 * @param input 当前测量值，应与设定值使用相同单位。
 * @return 角速度控制量。
 */
float PID_Test_Calculate(float input)
{
	uint32_t primask;

	/* 非有限测量值不污染 PID 历史状态。 */
	if (isfinite(input) == 0)
	{
		return pid_test_controller.out;
	}

	/* 保护 PID 状态，避免接收中断同时修改参数。 */
	primask = __get_PRIMASK();
	__disable_irq();

	/* 按设定值与当前测量值的直接差计算 PID。 */
	pid_test_controller.actual_current = input;
	PID_Update(&pid_test_controller);
	__set_PRIMASK(primask);
	return pid_test_controller.out;
}
