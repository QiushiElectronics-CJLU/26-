#include "pid_data.h"

/* 抓取 Y 方向的 PID 控制器，参数及运行状态初始为零。 */
PID_t PID_grab_y = {0};
/* 抓取 W 方向的 PID 控制器，参数及运行状态初始为零。 */
PID_t PID_grab_w = {0};
/* 归位 X 方向的 PID 控制器，参数及运行状态初始为零。 */
PID_t PID_home_x = {
	.kp = 5.0f,
	.ki = 0.0f,
	.kd = 0.0f,
	.mode_p = PID_PMODE_ENABLE,
	.mode_i = PID_IMODE_NORMAL,
	.mode_d = PID_DMODE_NORMAL,
	.error_intmax = 5000.0f,
	.error_intmin = -5000.0f,
	.outmax = 800.0f,
	.outmin = -800.0f,
	.out_deadzone = 5.0f
};
PID_t PID_home_y = {
	.kp = 5.0f,
	.ki = 0.0f,
	.kd = 0.0f,
	.mode_p = PID_PMODE_ENABLE,
	.mode_i = PID_IMODE_NORMAL,
	.mode_d = PID_DMODE_NORMAL,
	.error_intmax = 5000.0f,
	.error_intmin = -5000.0f,
	.outmax = 800.0f,
	.outmin = -800.0f,
	.out_deadzone = 5.0f
};
/* 角度 PID 控制器，参数及运行状态初始为零。 */
PID_t PID_angle =
{
	.kp = 7.5f,
	.ki = 0.0f,
	.kd = 0.0f,
	.mode_p = PID_PMODE_ENABLE,
	.mode_i = PID_IMODE_NORMAL,
	.mode_d = PID_DMODE_NORMAL,
	.error_intmax = 5000.0f,
	.error_intmin = -5000.0f,
	.outmax = 360.0f,
	.outmin = -360.0f,
	.out_deadzone = 0.5f
};


PID_t PID_radar_x = {0};
PID_t PID_radar_y = {0};
