/* 小车任务调度与动作控制，使用场地雷达坐标、视觉和航向驱动状态机。 */
#include "Task.h"
#include "main.h"
#include "Key.h"
#include "OLED.h"
#include "Cam.h"
#include "My_Uart_Rx.h"
#include "motor_m370.h"
#include "X_V2.h"
#include "pid_data.h"

// 时间标志位
static volatile uint32_t task_tick_ms;
static volatile uint8_t main_timer_flag;
static volatile uint8_t sensor_timer_flag;
static volatile uint8_t BLE_Tx_timer_flag;
static volatile uint8_t test_time10ms_flag;
static volatile uint8_t test_time100ms_flag;

// 动作标志位
static uint8_t task_start_flag;
static uint8_t task_motor_flag;
static uint8_t task_servo_arm_flag;

// 电机急停锁定标志：1 为锁定，选择场地后由 start 命令解除
static uint8_t motor_emergency_stop_flag;

static float speed_x;
static float speed_y;
static float speed_w;

static uint16_t target_x;
static uint16_t target_y;

// M0 陀螺仪航向
static float angle;

// 主控制状态机
static uint8_t mode_state;
/* 出发区抽签值为 1 至 4，零表示待配置。 */
static uint8_t task_start_zone = 0U;
/* 安全区抽签值，1 为红区，2 为蓝区，零表示待配置。 */
static uint8_t mode_safe_angle = 0U;
/* 记录本次开机是否已在 OLED 确认收到 CAM 数据。 */
static uint8_t task_cam_ready_flag;

static uint8_t target_colour; /* 0 未锁定，1 橙色，2 黑色，3 绿色，4 安全区。 */
static uint8_t target_kind; /* 0 未确定，1 伤员，2 物资。 */
static uint16_t judge_flag;



/* 当前锁定的同色目标编号，供搜索与传感器更新共享。 */
static uint8_t task_target_idx = 1U;
/* 锁定目标在本次传感器采样中取得了有效的新坐标。 */
static uint8_t task_target_fresh_flag;
/* 安全区判断失败时，请求寻物任务执行原有分离重整流程。 */
static uint8_t task_home_realign_flag;
/* 一为空爪后重搜，二为脱困居中后保留抓取进度重搜。 */
static uint8_t task_home_search_flag;
/* 首个绿色尚未送达安全区，搬运复核与失败重试均保持首绿规则。 */
static uint8_t task_home_first_green_flag;
/* 搬车和收到有效零值后的等待期间暂停状态机。 */
static uint8_t task_restart_wait_flag;
/* 传感器任务交给主任务的 CAM 异常状态和新数据通知。 */
static uint8_t task_restart_value;
static uint8_t task_restart_fresh_flag;
/* 转向目标和连续到位次数，供转向与中途复位共用。 */
static float task_turn_target_angle;
static uint8_t task_turn_aligned_count;
/* 将轮缘线速度从毫米每秒换算为电机每分钟转数。 */
static const float task_speed_k = 30.0f / (TASK_PI * TASK_WHEEL_RADIUS_MM);

static uint16_t test_flag1;
static uint16_t test_flag2;
static uint16_t test_flag3;

/* Task_Start 每十毫秒调度一次，倒车出门二百毫秒对应的周期数。 */
#define TASK_START_REVERSE_200MS_COUNT 20U

/**
 * @brief 原子读取由定时器中断发布的毫秒计数。
 * @param 无。
 * @return 已累计的毫秒数。
 */
uint32_t Task_GetTickMs(void)
{
	/* Cortex-M4 对齐的 32 位读取为单次总线访问。 */
	return task_tick_ms;
}

/**
 * @brief 在临界区内取走中断与主循环共享的周期标志。
 * @param flag 待读取并清零的周期标志地址。
 * @return 进入临界区时的标志值。
 */
static uint8_t Task_TakeTimerFlag(volatile uint8_t *flag)
{
	uint32_t irq_state;
	uint8_t flag_value;

	/* 保存原中断状态，避免破坏调用者已有的临界区。 */
	irq_state = __get_PRIMASK();
	__disable_irq();
	flag_value = *flag;
	*flag = 0U;
	__set_PRIMASK(irq_state);
	return flag_value;
}

/* ==================== 初始化 ==================== */
/**
 * @brief 初始化机械臂两路硬件 PWM 并设置开闸角度。
 * @param 无。
 * @return 无。
 */
void Task_Servo_Init(void)
{
	/* 新一号使用 PD12，新二号使用 PD13；先完成 MX_TIM4_Init。 */
	Servo_Init(&Servo1, 10.0f);						//120-0
	Servo_Init(&Servo2, 160.0f);					//9-130
}

/**
 * @brief 使用三个电机对象已设定的参数发送 M370 使能命令
 * @param 无
 * @return 无
 */
void Task_Motor_Init(void)
{
    /* 等待一百毫秒，再使能编号一的电机。 */
    HAL_Delay(100U);
    (void)MotorM370_Enable(&motor_m370_1);

    /* 间隔一百毫秒，使能编号二的电机。 */
    HAL_Delay(100U);
    (void)MotorM370_Enable(&motor_m370_2);

    /* 间隔一百毫秒，使能编号三的电机。 */
    HAL_Delay(100U);
    (void)MotorM370_Enable(&motor_m370_3);

    /* 留出一百毫秒处理时间，再返回主程序。 */
    HAL_Delay(100U);
		MotorM370_SetSpeeds(0.0f, 0.0f, 0.0f);

		HAL_Delay(100U);
}

/**
 * @brief 获取指定出发点的初始航向。
 * @param zone 已选出发点编号，范围为一至四。
 * @return 初始航向，单位为度。
 */
static int32_t Task_GetStartYaw(uint8_t zone)
{
	/* 一号、二号点朝向正九十度，三号、四号点朝向负九十度。 */
	return (zone <= 2U) ? 90 : -90;
}

/**
 * @brief 获取对应出发区倒车出门前的目标航向。
 * @param zone 已选出发点编号，范围为一至四。
 * @return 目标航向，单位为度；无效编号返回零。
 */
static float Task_GetStartExitYaw(uint8_t zone)
{
	/* 根据各出发区初始航向和指定左右转向 135 度换算绝对目标角。 */
	switch (zone)
	{
		case 1U: return -135.0f;
		case 2U: return -45.0f;
		case 3U: return 135.0f;
		case 4U: return 45.0f;
		default: return 0.0f;
	}
}

/**
 * @brief 根据当前场地配置刷新 OLED 英文显示。
 * @param 无。
 * @return 无。
 */
static void Task_ShowStartConfig(void)
{
	/* 刷新前三行的出发点、安全区和初始航向，保留第四行。 */
	OLED_ClearArea(0, 0, 128U, 48U);
	OLED_ShowString(0, 0, "Start Zone:", OLED_8X16);
	OLED_ShowChar(96, 0, (task_start_zone == 0U) ? '-' : (char)('0' + task_start_zone), OLED_8X16);
	OLED_ShowString(0, 16, "Safe Zone:", OLED_8X16);
	OLED_ShowString(88, 16, (mode_safe_angle == 0U) ? "-" : ((mode_safe_angle == 1U) ? "Red" : "Blue"), OLED_8X16);
	OLED_ShowString(0, 32, "Init Yaw:", OLED_8X16);
	if (task_start_zone == 0U)
	{
		OLED_ShowChar(80, 32, '-', OLED_8X16);
	}
	else
	{
		OLED_ShowSignedNum(80, 32, Task_GetStartYaw(task_start_zone), 2U, OLED_8X16);
	}
	OLED_UpdateArea(0, 0, 128U, 48U);
}

/**
 * @brief 初始化机械臂、电机和 OLED 发车配置。
 * @param  无
 * @return 无
 */
void Task_Init(void)
{
	Task_Servo_Init();
	Task_Motor_Init();

	/* 上电显示当前场地参数。 */
	OLED_Init();
	Task_ShowStartConfig();
}

/* ==================== 定时 ==================== */
/**
 * @brief  定时器任务，产生不同周期的定时标志位
 * @param  无
 * @return 无
 */
void Task_Timer(void)
{
	static uint8_t counter_10ms, counter_100ms;
	task_tick_ms++;
	counter_10ms++;
	counter_100ms++;

	if (counter_10ms >= 10)
	{
		counter_10ms = 0;
		sensor_timer_flag = 1;
		main_timer_flag = 1;
		test_time10ms_flag = 1;
	}
	if (counter_100ms >= 100)
	{
		counter_100ms = 0;
		BLE_Tx_timer_flag = 1;
		test_time100ms_flag = 1;
	}
}

/**
 * @brief 按调用次数累计延时。
 * @param target_counter 本次延时需要累计的调用次数，零表示立即清零。
 * @return 到达指定次数时返回 1 并清零，否则返回 0。
 */
uint8_t Task_Delay(uint32_t target_counter)
{
	static uint32_t current_counter;
	current_counter++;
	if (current_counter >= target_counter)
	{
		current_counter = 0;
		return 1;
	}
	return 0;
}

/* ==================== 底盘控制 ==================== */
/**
 * @brief 清除本次转向的 PID 历史和连续到位计数。
 * @param 无。
 * @return 无。
 */
static void Task_ResetTurn(void)
{
	/* 清除积分、差分及到位历史，下次转向重新累计。 */
	PID_angle.error_int = 0.0f;
	PID_angle.error_current = 0.0f;
	PID_angle.error_past = 0.0f;
	PID_angle.dif_out = 0.0f;
	PID_angle.out = 0.0f;
	task_turn_aligned_count = 0U;
}

/**
 * @brief 设置底盘速度并触发电机控制任务。
 * @param x X方向速度，单位毫米每秒，正值向右。
 * @param y Y方向速度，单位毫米每秒，正值向前。
 * @param w 旋转角速度，单位度每秒，正值逆时针。
 * @return 无。
 */
void Task_Motor_Flag(float x, float y, float w)
{
	/* 更新三个方向的速度。 */
	speed_x = x;
	speed_y = y;
	speed_w = w;

	/* 触发电机任务的底盘速度解算分支。 */
	task_motor_flag = 100;
}

/**
 * @brief 处理急停与运动命令，解算并发送三轮电机速度。
 * @param 无
 * @return 无
 */
void Task_Motor(void)
{
	/* 急停锁定优先于自动任务和手动方向，始终输出三路零速度。 */
	if (motor_emergency_stop_flag == 1)
	{
		task_motor_flag = 0;
		MotorM370_SetSpeeds(0.0f, 0.0f, 0.0f);
		return;
	}

	uint8_t temp_flag;
	if (task_motor_flag == 0)return;
	temp_flag = task_motor_flag;
	task_motor_flag = 0;

	if (temp_flag == 0)//停止
	{
		MotorM370_SetSpeeds(0.0f, 0.0f, 0.0f);
	}
	else if (temp_flag == 1)//快速前进
	{
		MotorM370_SetSpeeds(300.0f, -300.0f, 0.0f);
	}
	else if (temp_flag == 100)
	{
		/* 将角速度从度每秒转换为弧度每秒，用于轮缘线速度计算。 */
		float angular_speed_rad = speed_w * TASK_PI / 180.0f;

		/* 一号右上、二号左上、三号下方；X向右、Y向前，三轮正转均对应逆时针旋转。 */
		motor_m370_1.target_speed_rpm = task_speed_k * (-TASK_WHEEL_SIN_30 * speed_x + TASK_WHEEL_COS_30 * speed_y + TASK_CHASSIS_RADIUS_MM * angular_speed_rad);
		motor_m370_2.target_speed_rpm = task_speed_k * (-TASK_WHEEL_SIN_30 * speed_x - TASK_WHEEL_COS_30 * speed_y + TASK_CHASSIS_RADIUS_MM * angular_speed_rad);
		motor_m370_3.target_speed_rpm = task_speed_k * (speed_x + TASK_CHASSIS_RADIUS_MM * angular_speed_rad);
		MotorM370_SetSpeeds(motor_m370_1.target_speed_rpm, motor_m370_2.target_speed_rpm, motor_m370_3.target_speed_rpm);
	}
	else if (temp_flag == 101)
	{
		MotorM370_SetSpeedsWithCurrentLimit(100.0f, -100.0f, 0.0f, 500);
	}

}

/**
 * @brief 计算目标航向与当前航向之间的最短角度误差。
 * @param target_angle 目标航向角，单位为度。
 * @param current_angle 当前航向角，单位为度。
 * @return 范围为 -180 至 180 度的航向误差。
 */
float Task_GetAngleError(float target_angle, float current_angle)
{
	float angle_error;

	/* 计算目标航向相对于当前航向的差值。 */
	angle_error = target_angle - current_angle;

	/* 修正偏航角跨越正负180度边界造成的误差。 */
	if (angle_error > 180.0f)
		angle_error -= 360.0f;
	else if (angle_error < -180.0f)
		angle_error += 360.0f;

	return angle_error;
}

/**
 * @brief 按最短方向转到指定绝对航向，连续十次满足误差要求才报告到位。
 * @param target_angle 目标绝对航向角，单位度，范围为负180至180。
 * @return 连续十次误差小于允许值且已请求停车时返回1，否则返回2。
 */
uint8_t Task_TurnToAngle(float target_angle)
{
	float angle_error;

	/* 更换目标航向时丢弃此前的到位次数。 */
	if (target_angle != task_turn_target_angle)
	{
		task_turn_aligned_count = 0U;
		task_turn_target_angle = target_angle;
	}

	/* 根据当前航向计算跨越正负180度边界后的最短误差。 */
	angle_error = Task_GetAngleError(target_angle, angle);

	/* 更新航向 PID 误差，供统一死区函数和后续输出复用。 */
	PID_angle.target = angle + angle_error;
	PID_angle.actual_current = angle;
	PID_Update(&PID_angle);

	/* 进入允许误差后持续请求停车，连续满足十次才允许切换任务状态。 */
	if (PID_IsWithinDeadzone(&PID_angle) != 0U)
	{
		/* 清除本次转向的 PID 历史，避免影响下次转向。 */
		PID_angle.error_int = 0.0f;
		PID_angle.error_current = 0.0f;
		PID_angle.error_past = 0.0f;
		PID_angle.dif_out = 0.0f;
		PID_angle.out = 0.0f;
		Task_Motor_Flag(0, 0, 0);

		/* 完成后清零计数，使下一次转向重新确认到位。 */
		task_turn_aligned_count++;
		if (task_turn_aligned_count >= TASK_TURN_STABLE_COUNT)
		{
			task_turn_aligned_count = 0U;
			return 1U;
		}
		return 2U;
	}

	/* 任意一次误差超出允许范围，都需要重新累计连续到位次数。 */
	task_turn_aligned_count = 0U;

	/* 超出死区时输出 PID 转向修正。 */
	Task_Motor_Flag(0, 0, -PID_angle.out);

	return 2U;
}

/* ==================== 机械臂控制 ==================== */
/**
 * @brief 使用新一号、二号舵机执行机械臂开关闸动作。
 * @param 无。
 * @return 无。
 */
void Task_Servo_Arm(void)
{
	uint8_t state;

	/* 读取并消费动作标志，空闲时保持当前 PWM 输出。 */
	if (task_servo_arm_flag == 0)return;
	state = task_servo_arm_flag;
	task_servo_arm_flag = 0;
	if (task_restart_wait_flag != 0U) return;

	/* 开闸时将一号舵机设为 30 度，二号舵机设为 130 度。 */
	if (state == 1)
	{
		Servo_SetAngle(&Servo1, 30.0f);
		Servo_SetAngle(&Servo2, 130.0f);
	}
	/* 关闸时将一号舵机设为 150 度，二号舵机设为 15 度。 */
	else if (state == 2)
	{
		Servo_SetAngle(&Servo1, 150.0f);
		Servo_SetAngle(&Servo2, 15.0f);
	}

}

/* ==================== 雷达定位与发车 ==================== */
/**
 * @brief 根据当前航向将前置雷达坐标换算为车体中心坐标。
 * @param radar_position 已校验的雷达地图坐标，单位毫米。
 * @param center_position 接收车体中心地图坐标的数组，保留小数和负值。
 * @return 无。
 */
static void Task_RadarToCenter(const uint16_t radar_position[CAM_POSITION_SIZE],
                              float center_position[CAM_POSITION_SIZE])
{
	const float angle_rad = angle * (TASK_PI / 180.0f);

	/* 沿车头反方向扣除安装偏移，地图 X 向右、Y 向下。 */
	center_position[0] = (float)radar_position[0] - TASK_RADAR_FORWARD_OFFSET_MM * cosf(angle_rad);
	center_position[1] = (float)radar_position[1] - TASK_RADAR_FORWARD_OFFSET_MM * sinf(angle_rad);
}

/**
 * @brief 读取新雷达坐标，控制底盘向指定地图坐标双轴平移。
 * @param point_x 目标地图横坐标，单位毫米。
 * @param point_y 目标地图纵坐标，单位毫米。
 * @return 两轴均到位并停车时返回一，行进中或无有效新坐标时返回零。
 */
static uint8_t Task_MoveToRadarPoint(float point_x, float point_y)
{
	uint16_t position[CAM_POSITION_SIZE];
	float center_position[CAM_POSITION_SIZE];
	float move_x = 0.0f;
	float move_y = 0.0f;

	/* 缺帧时保持上一条完整运动指令，等待下一帧。 */
	if (Cam_Radar_Take(position) == 0U)
		return 0U;

	/* 将目标偏差投影到车体的右向轴和前向轴。 */
	Task_RadarToCenter(position, center_position);
	const float error_x = point_x - center_position[0];
	const float error_y = point_y - center_position[1];
	const float angle_rad = angle * (TASK_PI / 180.0f);
	const float angle_sin = sinf(angle_rad);
	const float angle_cos = cosf(angle_rad);
	const float lateral_error = -error_x * angle_sin + error_y * angle_cos;
	const float forward_error = error_x * angle_cos + error_y * angle_sin;

	/* 各轴进入到位范围后停止该轴，两轴都到位时停车。 */
	if (fabsf(lateral_error) > TASK_START_POSITION_ERROR_MM)
		move_x = (lateral_error > 0.0f) ? TASK_START_RADAR_LATERAL_SPEED : -TASK_START_RADAR_LATERAL_SPEED;
	if (fabsf(forward_error) > TASK_START_POSITION_ERROR_MM)
		move_y = (forward_error > 0.0f) ? TASK_START_RADAR_FORWARD_SPEED : -TASK_START_RADAR_FORWARD_SPEED;
	Task_Motor_Flag(move_x, move_y, 0.0f);
	return (move_x == 0.0f && move_y == 0.0f) ? 1U : 0U;
}

/**
 * @brief 按出发区转向后倒车出门，运动至场地中心并原地转一圈。
 * @param 无
 * @return 无
 */
void Task_Start(void)
{
	/* 出门流程的当前状态。 */
	static uint8_t start_state;

	uint16_t position[CAM_POSITION_SIZE];

	/* 搬车时复位发车状态。 */
	if (task_restart_wait_flag != 0U)
	{
		start_state = 0U;
		return;
	}

	switch (start_state)
	{
		case 0:
			/* 出发区有效时开爪并进入出门目标航向调整。 */
			if (task_start_zone < 1U || task_start_zone > 4U)
				break;
			task_servo_arm_flag = 1U;
			start_state = 1U;
			break;

		case 1:
			/* 按出发区目标航向闭环转向，到位后开始倒车。 */
			if (Task_TurnToAngle(Task_GetStartExitYaw(task_start_zone)) == 1U)
			{
				Task_Motor_Flag(0.0f, -TASK_SPEED_Y101, 0.0f);
				start_state = 2U;
			}
			break;

		case 2:
			/* 倒车到原出门时长后关爪、停车并丢弃旧雷达坐标。 */
			if (Task_Delay(TASK_START_REVERSE_200MS_COUNT) == 1U)
			{
				task_servo_arm_flag = 2U;
				(void)Cam_Radar_Take(position);
				Task_Motor_Flag(0.0f, 0.0f, 0.0f);
				start_state = 4U;
			}
			break;

		case 4: /* 收到有效雷达坐标即控制底盘双轴平移。 */
			if (Task_MoveToRadarPoint(TASK_FIELD_CENTER_X_MM, TASK_FIELD_CENTER_Y_MM) != 0U)
				start_state = 5U;
			break;

		case 5:
			/* 设置转角基准，开始原地逆时针转一圈。 */
			IMU_M0_SetTurnOneCircleBase();
			Task_Motor_Flag(0, 0, TASK_SPEED_W102);
			start_state = 6U;
			break;

		case 6:
			/* 持续累计实际航向变化，转满一圈后停车并进入寻物流程。 */
			if (IMU_M0_IsTurnOneCircle() == 1U)
			{
				start_state = 0U;
				mode_state = 1U;
				Task_Motor_Flag(0, 0, 0);
			}
			break;
	}
}

/* ==================== 寻物与抓取 ==================== */
/**
 * @brief 按颜色和编号原子取得当前目标的新坐标。
 * @param colour 目标颜色或安全区编号。
 * @param target_idx 同色目标编号，范围为一至三。
 * @param position 接收目标横纵坐标的数组。
 * @return 一表示已取得新数据，零表示没有新数据。
 */
static uint8_t Task_TargetTake(uint8_t colour, uint8_t target_idx, uint16_t position[CAM_POSITION_SIZE])
{
	/* 每个目标只消费对应编号的完整坐标快照，零坐标同样向任务传递。 */
	switch (colour)
	{
		case 1U: return Cam_Orange_Take(position);
		case 2U:
			if (target_idx == 3U)
				return Cam_Black3_Take(position);
			return (target_idx == 2U) ? Cam_Black2_Take(position) : Cam_Black1_Take(position);
		case 3U:
			if (target_idx == 3U)
				return Cam_Green3_Take(position);
			return (target_idx == 2U) ? Cam_Green2_Take(position) : Cam_Green1_Take(position);
		case 4U: return Cam_SafeZone_Take(position);
		default: return 0U;
	}
}

/**
 * @brief 首次抓取绿色，后续按搜索圈数和颜色优先级抓取物块。
 * @param 无。
 * @return 无。
 */
void Task_FineTarget(void)
{
	/* 搜索分支与本次搬运状态。 */
	static uint8_t search_round = 1U; //第一圈橙黑，第二圈起全色；满圈递增至第四档
	static uint8_t state = 0U;       //寻找与抓取任务状态
	static uint8_t green_flag = 0U;  //首个绿色是否已完成抓取验爪
	static uint8_t grab_count;       //本次搬运已确认的黑绿抓取次数
	static uint8_t first_colour;     //本次搬运第一次抓取的颜色
	static uint8_t first_idx;        //第一次抓取的同色目标编号

	/* 接近和摆头共用的跨周期记录。 */
	static uint8_t right_count;      //目标连续对准计数
	static uint8_t lost_count;       //目标连续丢失计数
	static uint8_t temp_side;        //摆头方向
	static uint16_t swing_target_x;  //最后有效的目标横坐标，供摆头使用

	/* 验爪跨帧记录。 */
	static uint16_t temp_judge;      //上次参与连续判断的结果
	static uint8_t judge_same_count; //相同判断结果连续计数
	static uint8_t judge_wait_count; //本次判断等待的控制周期数

	/* 贴墙标志和离墙后的目标状态。 */
	static uint8_t wall_near_flag;            //最近有效墙距不超过离墙阈值
	static uint8_t wall_clearance_next_state; //离墙后进入的状态
	static uint8_t wander_target_idx;         //当前游走点编号

	/* 本周期的搜索条件与选中目标。 */
	float search_speed;
	uint8_t search_circle_flag = 0U;
	uint8_t minimum_speed_circle_flag = 0U;
	uint8_t search_heading_allowed;
	uint8_t selected_colour = 0U;
	uint8_t selected_idx = 1U;
	uint16_t selected_position[CAM_POSITION_SIZE];

	/* 本周期的接近目标点。 */
	int approach_target_x;
	int approach_target_y;

	/* 本次验爪帧解码出的颜色数量。 */
	uint16_t orange_count;
	uint16_t black_count;
	uint16_t green_count;

	/* 清除被中断的寻物动作，只保留已送达的首绿进度。 */
	if (task_restart_wait_flag != 0U)
	{
		search_round = 2U;
		state = 0U;
		if (task_home_first_green_flag != 0U)
			green_flag = 0U;
		grab_count = 0U;
		first_colour = 0U;
		first_idx = 0U;
		right_count = 0U;
		lost_count = 0U;
		temp_side = 0U;
		swing_target_x = 0U;
		temp_judge = 0U;
		judge_same_count = 0U;
		judge_wait_count = 0U;
		wall_near_flag = 0U;
		wall_clearance_next_state = 0U;
		return;
	}

	/* 消费安全区返回或脱困居中的请求，重新选择寻物入口。 */
	if (task_home_realign_flag != 0U || task_home_search_flag != 0U)
	{
		state = (task_home_realign_flag != 0U) ? 150U : 0U;
		wall_near_flag = 0U;
		/* 安全区返回需要清除抓取记录，单纯居中后保留爪内物块记录。 */
		if (task_home_realign_flag != 0U || task_home_search_flag == 1U)
		{
			if (task_home_first_green_flag != 0U)
			{
				green_flag = 0U;
				task_home_first_green_flag = 0U;
			}
			grab_count = 0U;
			first_colour = 0U;
			first_idx = 0U;
		}
		task_home_realign_flag = 0U;
		task_home_search_flag = 0U;
		target_colour = 0U;
		target_kind = 0U;
		right_count = 0U;
		lost_count = 0U;
		task_target_idx = 1U;
	}

	/* 寻物至离墙期间查看雷达快照，保留游走等流程的取帧机会。 */
	if (state <= 110U && (mode_safe_angle == 1U || mode_safe_angle == 2U))
	{
		uint16_t radar_position[CAM_POSITION_SIZE];

		/* 缺帧时保留最近一次判断。 */
		if (Cam_Radar_Peek(radar_position) != 0U)
		{
			float center_position[CAM_POSITION_SIZE];
			float wall_distance;

			Task_RadarToCenter(radar_position, center_position);
			wall_distance = (mode_safe_angle == 1U) ? center_position[1] :
				(float)TASK_FIELD_SIZE_MM - center_position[1];
			wall_near_flag = (wall_distance <= TASK_SECOND_WALL_CLEARANCE_MM) ? 1U : 0U;
		}
	}

	/* 第二次抓取使用独立定位参数，第一次沿用原物资定位参数。 */
	approach_target_x = (grab_count != 0U) ? TASK_SECOND_TARGET_X : CAM_TARGET_X;
	approach_target_y = (grab_count != 0U) ? TASK_SECOND_TARGET_Y : CAM_TARGET_Y;

	/* 搜索和接近时持续累计转角，短暂发现目标不打断圈次推进。 */
	if (green_flag == 1U && (state == 11U || state == 12U || state == 20U || state == 21U || state == 22U || state == 23U))
	{
		if (IMU_M0_IsTurnOneCircle() == 1U)
		{
			/* 保存本周期搜索满圈事件，供携带物块时的搜索退出判断使用。 */
			if (state == 12U)
				search_circle_flag = 1U;
			if (state == 12U && search_round >= 4U)
				minimum_speed_circle_flag = 1U;
			/* 第二档开放全色，第四档起保持四分之一速度。 */
			if (search_round < 4U)
				search_round++;
			IMU_M0_SetTurnOneCircleBase();
		}
	}

	/* 根据圈数选择当前转速。 */
	if (search_round >= 4U)
		search_speed = TASK_SPEED_W201_ROUND4;
	else if (search_round >= 3U)
		search_speed = TASK_SPEED_W201_ROUND3;
	else
		search_speed = TASK_SPEED_W201;
	/* 两条搜索分支共用航向限制和目标快照。 */
	search_heading_allowed = !((mode_safe_angle == 1U && angle >= -120 && angle <= -60) ||
	                           (mode_safe_angle == 2U && angle >= 60 && angle <= 120));

	switch (state)
	{
		case 0://第一次，寻找绿色
		{
			Task_Motor_Flag(0, 0, search_speed);

			if (green_flag == 1)
			{
				/* 沿用已开放的颜色档位，只重设转角基准。 */
				IMU_M0_SetTurnOneCircleBase();
				state = 10U;
			}
			else
				state = 1;
			break;
		}
		case 1:
		{
			uint16_t target_data[CAM_POSITION_SIZE];

			/* 检测到绿色物块后开始接近。 */
			if (Task_TargetTake(3U, 1U, target_data) == 1U &&
				(target_data[0] != 0U || target_data[1] != 0U))
			{
				task_target_idx = 1U;
				Task_Motor_Flag(0, 0, 0);
				target_colour = 3U;
				target_kind = 2U;
				target_x = target_data[0];
				target_y = target_data[1];
				lost_count = 0U;
				task_target_fresh_flag = 0U;
				state = 20;
			}
			else
				Task_Motor_Flag(0, 0, search_speed);
			break;
		}
		case 10: /* 按圈次和爪内物块决定搜索范围。 */
			state = (search_round == 1U && grab_count == 0U) ? 11U : 12U;
			break;
		case 11: /* 第一圈搜索橙色和黑色。 */
		{
			uint16_t black_position[CAM_POSITION_SIZE];

			/* 第一圈结束时立即开放全色，使用当前周期的新快照。 */
			if (search_round >= 2U)
			{
				state = 12U;
			}
			else
			{
				/* 消费绿色快照，第一圈按橙色优先、黑色其次选择。 */
				(void)Task_TargetTake(3U, 1U, black_position);
				if (search_heading_allowed != 0U &&
					Task_TargetTake(1U, 1U, selected_position) == 1U &&
					(selected_position[0] != 0U || selected_position[1] != 0U))
					selected_colour = 1U;
				else if (search_heading_allowed != 0U &&
					Task_TargetTake(2U, 1U, black_position) == 1U &&
					(black_position[0] != 0U || black_position[1] != 0U))
				{
					selected_colour = 2U;
					selected_position[0] = black_position[0];
					selected_position[1] = black_position[1];
				}
				if (selected_colour == 0U)
					Task_Motor_Flag(0, 0, search_speed);
				break;
			}
		}
		/* fall through */
		case 12: /* 按颜色优先级和目标编号搜索。 */
		{
			uint16_t orange_data[CAM_POSITION_SIZE] = {0U};
			uint16_t black_data[3][CAM_POSITION_SIZE] = {{0U}};
			uint16_t green_data[3][CAM_POSITION_SIZE] = {{0U}};
			const uint8_t target_limit = (grab_count != 0U) ? 3U : 1U;

			/* 原子取得各候选快照，无新帧时保留初始零坐标。 */
			(void)Task_TargetTake(1U, 1U, orange_data);
			for (uint8_t target_idx = 1U; target_idx <= target_limit; target_idx++)
			{
				if (!(grab_count != 0U && first_colour == 2U && first_idx == target_idx))
					(void)Task_TargetTake(2U, target_idx, black_data[target_idx - 1U]);
				if (!(grab_count != 0U && first_colour == 3U && first_idx == target_idx))
					(void)Task_TargetTake(3U, target_idx, green_data[target_idx - 1U]);
			}

			/* 安全区航向内跳过目标选择，其余航向使用对应搜索分支。 */
			if (search_heading_allowed != 0U)
			{
				/* 先按颜色优先级检查，再在同色目标中按编号升序选择。 */
				if (grab_count == 0U && (orange_data[0] != 0U || orange_data[1] != 0U))
					selected_colour = 1U;
				for (uint8_t target_idx = 1U; target_idx <= target_limit && selected_colour == 0U; target_idx++)
				{
					if (black_data[target_idx - 1U][0] != 0U || black_data[target_idx - 1U][1] != 0U)
					{
						selected_colour = 2U;
						selected_idx = target_idx;
					}
				}
				for (uint8_t target_idx = 1U; search_round >= 2U && target_idx <= target_limit && selected_colour == 0U; target_idx++)
				{
					if (green_data[target_idx - 1U][0] != 0U || green_data[target_idx - 1U][1] != 0U)
					{
						selected_colour = 3U;
						selected_idx = target_idx;
					}
				}
			}

			/* 保存选中的坐标，交给两条搜索分支共用的锁定流程。 */
			if (selected_colour != 0U)
			{
				const uint16_t *target_data;

				if (selected_colour == 1U)
					target_data = orange_data;
				else if (selected_colour == 2U)
					target_data = black_data[selected_idx - 1U];
				else
					target_data = green_data[selected_idx - 1U];
				selected_position[0] = target_data[0];
				selected_position[1] = target_data[1];
			}
			else if (grab_count != 0U && search_circle_flag != 0U)
			{
				/* 第二次转满一圈仍无允许目标时，带已有物块直接寻找安全区。 */
				Task_Motor_Flag(0, 0, 0);
				state = 255U;
			}
			else if (grab_count == 0U && search_round >= 4U && minimum_speed_circle_flag != 0U)
			{
				/* 最低速完整搜索仍无物块时，切换到下一个一米游走点。 */
				search_circle_flag = 0U;
				wander_target_idx ^= 1U;
				Task_Motor_Flag(0, 0, 0);
				state = 26U;
			}
			else
			{
				/* 未选中目标时按当前圈次更新旋转速度，包括安全区航向内。 */
				Task_Motor_Flag(0, 0, search_speed);
			}
			break;
		}
		case 26U: /* 使用雷达向游走点移动。 */
		{
			const float wander_x = (wander_target_idx == 0U) ?
				TASK_WANDER_POINT_X_LEFT_MM : TASK_WANDER_POINT_X_RIGHT_MM;

			if (Task_MoveToRadarPoint(wander_x, TASK_WANDER_POINT_Y_MM) != 0U)
			{
				/* 到达游走点后重新开始最低速原地搜索。 */
				IMU_M0_SetTurnOneCircleBase();
				search_circle_flag = 0U;
				state = 12U;
			}
			break;
		}
		case 20://判断目标距离并选择运动分支
		{
			uint8_t inside_first_target_rect;

			/* 每个控制周期只消费一次通知，短时缺数继续使用最近的有效坐标。 */
			if (task_target_fresh_flag != 0U)
			{
				task_target_fresh_flag = 0U;
				lost_count = 0U;
			}
			else if (++lost_count >= TASK_TARGET_LOST_COUNT)
			{
				Task_Motor_Flag(0, 0, 0);
				lost_count = 0U;
				target_colour = 0U;
				target_kind = 0U;
				right_count = 0U;
				/* 首次继续找绿色，后续返回所选搜索分支并保留当前速度和累计转角。 */
				state = (green_flag == 0U) ? 1U : 10U;
				break;
			}
			/* 补抓目标已经在爪内时，直接使用现有验爪流程。 */
			inside_first_target_rect = (target_x >= TASK_FIRST_TARGET_X_MIN && target_x <= TASK_FIRST_TARGET_X_MAX &&
			                           target_y >= TASK_FIRST_TARGET_Y_MIN && target_y <= TASK_FIRST_TARGET_Y_MAX);
			if (grab_count != 0U && inside_first_target_rect != 0U)
				goto start_grab_judge;

			/* 到位后物块可能被爪子遮挡，先保存有效横坐标供后续摆头判断。 */
			swing_target_x = target_x;

			/* 首抓使用到位矩形，补抓的爪外目标使用第二目标点误差。 */
			if (inside_first_target_rect != 0U ||
				(grab_count != 0U &&
				 abs(approach_target_y - target_y) <= CAM_ERROR_Y1 &&
				 abs(approach_target_x - target_x) <= CAM_ERROR_X1))
				right_count++;
			else
				right_count = 0U;
			if (right_count >= TASK_TARGET_ALIGN_COUNT)
			{
				right_count = 0U;
				Task_Motor_Flag(0, 0, 0);
				/* 首次直接入框，已有一个黑绿物块时改走抬爪前进抓取。 */
				state = (grab_count == 0U) ? 40U : 30U;
				break;
			}

			/* 第二次先判断远近，近段再按横向误差选择平移或旋转后退。 */
			if (grab_count != 0U)
			{
				/* 纵坐标小于第二次远近分界时复用远段控制，接近过程中保持落爪。 */
				if (target_y < TASK_SECOND_NEAR_Y)
				{
					state = 21U;
					goto target_far_approach;
				}
				if (abs(approach_target_x - (int)target_x) <= TASK_SECOND_BRANCH_ERROR_X)
				{
					state = 22U;
					goto target_near_approach;
				}
				state = 23U;
				goto target_close_approach;
			}

			/* 第一次按纵坐标判断远近，近段按横向偏差选择运动方式。 */
			if (target_y < TASK_TARGET_NEAR_Y)
			{
				state = 21U;
				goto target_far_approach;
			}
			else if (abs(CAM_TARGET_X - target_x) <= TASK_TARGET_BRANCH_ERROR_X)
			{
				/* 携带第一个物块时保持落爪，到位后由抓取状态抬爪。 */
				if (grab_count == 0U)
					task_servo_arm_flag = 1U;
				state = 22U;
				goto target_near_approach;
			}
			else
			{
				state = 23U;
				goto target_close_approach;
			}
		}
		case 21://远距离旋转并前后接近
		target_far_approach:
		{
			float approach_y = 0.0f;
			float approach_w = 0.0f;

			/* 横向误差控制旋转，保持远距离的原有转向速度。 */
			if (abs(approach_target_x - target_x) > CAM_ERROR_X1)
				approach_w = (target_x <= approach_target_x) ? TASK_SPEED_W202 : -TASK_SPEED_W202;
			/* 前后误差控制距离，保持原有前进和半速后退。 */
			if (abs(approach_target_y - target_y) > CAM_ERROR_Y1)
				approach_y = (target_y <= approach_target_y) ? TASK_SPEED_Y201 : -TASK_SPEED_Y201 / 2;
			/* 同帧输出后返回距离判断，不锁定运动分支。 */
			Task_Motor_Flag(0, approach_y, approach_w);
			state = 20U;
			break;
		}
		case 22://近距离平移并前后接近
		target_near_approach:
		{
			float approach_x = 0.0f;
			float approach_y = 0.0f;

			/* 两次抓取共用平移速度，按各自目标坐标对准且不旋转。 */
			if (abs(approach_target_x - target_x) > CAM_ERROR_X1)
				approach_x = (target_x <= approach_target_x) ? -TASK_SPEED_X201 : TASK_SPEED_X201;
			if (abs(approach_target_y - target_y) > CAM_ERROR_Y1)
				approach_y = (target_y <= approach_target_y) ? TASK_SPEED_Y201_NEAR : -TASK_SPEED_Y201 / 2;
			/* 同帧输出后返回距离判断，两轴到位时输出零速度。 */
			Task_Motor_Flag(approach_x, approach_y, 0);
			state = 20U;
			break;
		}
		case 23://近段横向偏差较大时旋转并持续后退
		target_close_approach:
		{
			float approach_w = 0.0f;

			/* 按横向误差左右旋转，横向到位后停止旋转。 */
			if (abs(approach_target_x - target_x) > CAM_ERROR_X1)
				approach_w = (target_x <= approach_target_x) ? TASK_SPEED_W202 : -TASK_SPEED_W202;
			/* 后退与旋转同时输出，下一周期重新判断距离。 */
			Task_Motor_Flag(0, -TASK_SPEED_Y201_CLOSE_BACK, approach_w);
			state = 20U;
			break;
		}




		case 30://抓物块,抬起爪子
		{
			task_servo_arm_flag = 1;
			state = 31;
			break;
		}
		case 31://爪子抬起ing，前进
		{
			if (Task_Delay(TASK_TIME_GRAB))
			{
				Task_Motor_Flag(0, TASK_SPEED_Y202, 0);
				state = 32;
			}
			break;
		}
		case 32://前进ing，爪子落下ing
		{
			if (Task_Delay(TASK_TIME_FANDB))
			{
				task_servo_arm_flag = 2;
				Task_Motor_Flag(0, 0, 0);
				state = 33;
			}
			break;
		}
		case 33://爪子落下ing，摆头
		{
			if (Task_Delay(TASK_TIME_GRAB))
			{
				/* 新坐标有效时更新摆头依据，丢失时沿用到位前最后有效位置。 */
				if (target_x != 0U || target_y != 0U)
					swing_target_x = target_x;
				if (swing_target_x < approach_target_x)
				{
					Task_Motor_Flag(0, 0, TASK_SPEED_W203);
					temp_side = 2;
				}
				else
				{
					Task_Motor_Flag(0, 0, -TASK_SPEED_W203);
					temp_side = 1;
				}
				state = 34;
			}
			break;
		}
		case 34://摆头ing，摆回头
		{
			if (Task_Delay(TASK_TIME_ECSTASY))
			{
				if (temp_side == 1)
					Task_Motor_Flag(0, 0, TASK_SPEED_W203);
				else if (temp_side == 2)
					Task_Motor_Flag(0, 0, -TASK_SPEED_W203);
				temp_side = 0;
				state = 35;
			}
			break;
		}
		case 35://摆回头ing，停车判断
		{
			if (Task_Delay(TASK_TIME_ECSTASY))
			{
				Task_Motor_Flag(0, 0, 0);
				/* 开始检查前丢弃旧判断帧，并重新累计连续相同的新帧。 */
				(void)Cam_Judge_GetFlag();
				judge_same_count = 0U;
				judge_wait_count = 0U;
				temp_judge = 0U;
			state = 100;
			}
			break;
		}

		case 40://放爪子，
		{
			task_servo_arm_flag = 2;
			Task_Motor_Flag(0, 0, 0);
			state = 41;
			break;
		}
		case 41://爪子落下ing，摆头
		{
			if (Task_Delay(TASK_TIME_GRAB))
			{
				/* 首次抓取同样拒绝用丢失零坐标覆盖摆头依据。 */
				if (target_x != 0U || target_y != 0U)
					swing_target_x = target_x;
				if (swing_target_x < CAM_TARGET_X)
				{
					Task_Motor_Flag(0, 0, TASK_SPEED_W203);
					temp_side = 2;
				}
				else
				{
					Task_Motor_Flag(0, 0, -TASK_SPEED_W203);
					temp_side = 1;
				}
				state = 42;
			}
			break;
		}
		case 42://摆头ing，摆回头
		{
			if (Task_Delay(TASK_TIME_ECSTASY))
			{
				if (temp_side == 1)
					Task_Motor_Flag(0, 0, TASK_SPEED_W203);
				else if (temp_side == 2)
					Task_Motor_Flag(0, 0, -TASK_SPEED_W203);
				temp_side = 0;
				state = 43;
			}
			break;
		}
		case 43://摆回头ing，停车判断
		{
			if (!Task_Delay(TASK_TIME_ECSTASY))
				break;

		start_grab_judge:
			/* 停车并丢弃旧判断帧，重新累计连续相同的新帧。 */
			Task_Motor_Flag(0, 0, 0);
			(void)Cam_Judge_GetFlag();
			right_count = 0U;
			judge_same_count = 0U;
			judge_wait_count = 0U;
			temp_judge = 0U;
			state = 100U;
			break;
		}

		case 100:
		{
			/* 累计本次等待的控制周期，新帧不重置计数，超时进入分离重试。 */
			judge_wait_count++;
			if (judge_wait_count >= TASK_JUDGE_TIMEOUT_COUNT)
			{
				judge_same_count = 0U;
				state = 150;
				break;
			}

			/* 仅在摄像头收到新的判断帧时更新连续帧计数。 */
			if (Cam_Judge_Take(&judge_flag) == 0U)return;
			/* 判断值变化时从当前帧重新计数。 */
			if (temp_judge == judge_flag)
			{
				if (judge_same_count < TASK_JUDGE_STABLE_FRAME_COUNT)
				{
					judge_same_count++;
				}
			}
			else
			{
				temp_judge = judge_flag;
				judge_same_count = 1U;
			}

			/* 达到设定数量的连续相同新帧后才进入后续状态判断。 */
			if (judge_same_count < TASK_JUDGE_STABLE_FRAME_COUNT)
			{
				return;
			}
			judge_same_count = 0U;

			/* 解码各颜色数量，按蓝色、橙色、黑绿物块的优先级判断。 */
			orange_count = CAM_JUDGE_COUNT(judge_flag, CAM_JUDGE_ORANGE_SHIFT);
			black_count = CAM_JUDGE_COUNT(judge_flag, CAM_JUDGE_BLACK_SHIFT);
			green_count = CAM_JUDGE_COUNT(judge_flag, CAM_JUDGE_GREEN_SHIFT);
			if (judge_flag == 0U)
			{
				/* 空爪时释放旧目标，首绿未抓到则继续专搜绿色。 */
				grab_count = 0U;
				first_colour = 0U;
				first_idx = 0U;
				target_colour = 0U;
				target_kind = 0U;
				task_target_idx = 1U;
				task_target_fresh_flag = 0U;
				state = (green_flag == 0U) ? 1U : 10U;
			}
			else if (orange_count > CAM_JUDGE_MAX_COUNT || black_count > CAM_JUDGE_MAX_COUNT ||
				green_count > CAM_JUDGE_MAX_COUNT || black_count + green_count > TASK_BLACK_GREEN_MAX_COUNT ||
				CAM_JUDGE_COUNT(judge_flag, CAM_JUDGE_BLUE_SHIFT) != 0U)
			{
				/* 非法数量或蓝色物块均进入分离重试。 */
				state = 150U;
			}
			else if (green_flag == 0U)
			{
				/* 首次仅单个绿色放行。 */
				if (green_count == 1U && orange_count == 0U && black_count == 0U)
				{
					green_flag = 1U;
					task_home_first_green_flag = 1U;
					target_kind = 2U;
					state = 255U;
				}
				else state = 150U;
			}
			else if (orange_count != 0U)
			{
				/* 单橙按实际类型回家，清除补抓计数以免回家入口覆盖类型。 */
				if (orange_count == 1U && black_count == 0U && green_count == 0U)
				{
					target_kind = 1U;
					grab_count = 0U;
					wall_clearance_next_state = 255U;
					state = 110U;
				}
				else state = 150U;
			}
			else if (black_count + green_count == 0U)
			{
				/* 空爪清零并分离重试。 */
				state = 150U;
			}
			else if (black_count + green_count >= 2U)
			{
				/* 判断框内已有至少两个黑绿物块，离墙后直接回家。 */
				grab_count = 2U;
				wall_clearance_next_state = 255U;
				right_count = 0U;
				lost_count = 0U;
				state = 110U;
			}
			else
			{
				/* 首个物块记录排除编号；补抓后仍为单个时保留补抓模式继续搜索。 */
				if (grab_count == 0U)
				{
					grab_count = 1U;
					first_colour = (black_count != 0U) ? 2U : 3U;
					first_idx = task_target_idx;
					/* 首个物块验爪确认时建立补抓一圈的航向基准。 */
					IMU_M0_SetTurnOneCircleBase();
				}
				target_colour = 0U;
				target_kind = 0U;
				right_count = 0U;
				lost_count = 0U;
				wall_clearance_next_state = 10U;
				state = 110U;
			}
			break;
		}

		case 110: /* 按寻物期间保存的贴墙标志决定是否离墙。 */
		{
			float map_y_speed;
			float angle_rad;

			/* 已离墙或本轮没有有效判断时，直接进入后续任务。 */
			if (wall_near_flag == 0U)
			{
				Task_Motor_Flag(0, 0, 0);
				right_count = 0U;
				lost_count = 0U;
				state = wall_clearance_next_state;
				break;
			}

			/* 安全区未配置时停车，避免使用错误的离墙方向。 */
			if (mode_safe_angle != 1U && mode_safe_angle != 2U)
			{
				Task_Motor_Flag(0, 0, 0);
				break;
			}

			/* 将场地内法线速度按当前航向投影到车体横移和前后轴。 */
			map_y_speed = (mode_safe_angle == 1U) ? TASK_SECOND_WALL_CLEARANCE_SPEED_MM_S :
				-TASK_SECOND_WALL_CLEARANCE_SPEED_MM_S;
			angle_rad = angle * (TASK_PI / 180.0f);
			Task_Motor_Flag(map_y_speed * cosf(angle_rad),
				map_y_speed * sinf(angle_rad), 0.0f);
			break;
		}

		{//修改
		case 150://抬爪子
			/* 判断错误或等待超时均清零，经原分离动作后重新进行第一次抓取。 */
			grab_count = 0U;
			first_colour = 0U;
			task_target_idx = 1U;
			task_servo_arm_flag = 1;
			state = 151;
			break;
		case 151://抬爪子ing，然后再后退
			if (Task_Delay(TASK_TIME_GRAB))
			{
				Task_Motor_Flag(0, -TASK_SPEED_Y202, 0);
				state = 152;
			}
			break;
		case 152://后退ing，落爪子
			if (Task_Delay(TASK_TIME_FANDB * 0.75))
			{
				task_servo_arm_flag = 2;
				Task_Motor_Flag(0, 0, 0);
				state = 153;
			}
			break;
		case 153://落爪子ing，前进分离
			if (Task_Delay(TASK_TIME_GRAB))
			{
				Task_Motor_Flag(0, TASK_SPEED_Y202, 0);
				state = 154;
			}
			break;
		case 154://前进ing，然后旋转1
			if (Task_Delay(TASK_TIME_FANDB))
			{
				Task_Motor_Flag(0, 0, TASK_SPEED_W204);
				state = 155;
			}
			break;
		case 155://旋转1ing，然后旋转2
			if (Task_Delay(TASK_TIME_SPIN))
			{
				Task_Motor_Flag(0, 0, -TASK_SPEED_W204);
				state = 156;
			}
			break;
		case 156: /* 等待分离摆头完成。 */
			if (Task_Delay(TASK_TIME_SPIN * 2))
			{
				/* 回家异常已清除目标，停车后重新搜索；仍有目标时继续接近。 */
				if (target_colour == 0U)
				{
					Task_Motor_Flag(0, 0, 0);
					state = 0U;
				}
				else
				{
					Task_Motor_Flag(0, 0, TASK_SPEED_W204);
					state = 20U;
				}
			}
			break;
//		case 157://等待旋转3，然后结束
//			if (Task_Delay(TASK_TIME_SPIN))
//			{
//				Task_Motor_Flag(0, 0, 0);
//				state = 20;
//			}
//			break;
		}
		case 255://结束
			/* 补抓搜索可能清空目标类型，已有黑绿物块直接回家时恢复物资类型。 */
			if (grab_count != 0U)
				target_kind = 2U;
			/* 本次搬运完成，下一次从第一个物块开始。 */
			wall_near_flag = 0U;
			grab_count = 0U;
			first_colour = 0U;
			first_idx = 0U;
			task_target_idx = 1U;
			target_colour = 0;
			state = 0;
			mode_state = 2;
			break;
	}


	/* 锁定搜索选出的完整快照，停车并开始接近。 */
	if (selected_colour != 0U)
	{
		Task_Motor_Flag(0, 0, 0);
		target_colour = selected_colour;
		target_kind = (selected_colour == 1U) ? 1U : 2U;
		task_target_idx = selected_idx;
		target_x = selected_position[0];
		target_y = selected_position[1];
		lost_count = 0U;
		task_target_fresh_flag = 0U;
		right_count = 0U;
		state = 20U;
	}
	test_flag2 = state;
	test_flag3 = judge_flag;
}

/* ==================== 回家与投放 ==================== */
/**
 * @brief 检查爪内组合是否满足当前搬运阶段的颜色与数量要求。
 * @param value 摄像头判断值，各颜色数量按四位编码。
 * @param required_kind 需要匹配的投放类型，零表示不限类型。
 * @return 一表示允许继续回家，零表示应当停止回家。
 */
static uint8_t Task_HomeJudgeValid(uint16_t value, uint8_t required_kind)
{
	uint16_t orange_count;
	uint16_t black_count;
	uint16_t green_count;

	/* 解码完整判断快照，拒绝蓝色和超出单色或黑绿合计上限的组合。 */
	orange_count = CAM_JUDGE_COUNT(value, CAM_JUDGE_ORANGE_SHIFT);
	black_count = CAM_JUDGE_COUNT(value, CAM_JUDGE_BLACK_SHIFT);
	green_count = CAM_JUDGE_COUNT(value, CAM_JUDGE_GREEN_SHIFT);
	if (CAM_JUDGE_COUNT(value, CAM_JUDGE_BLUE_SHIFT) != 0U || orange_count > CAM_JUDGE_MAX_COUNT ||
		black_count > CAM_JUDGE_MAX_COUNT || green_count > CAM_JUDGE_MAX_COUNT ||
		black_count + green_count > TASK_BLACK_GREEN_MAX_COUNT)
		return 0U;

	/* 投放复核要求非空组合与已对准的投放类型一致。 */
	if (value != 0U && required_kind != 0U &&
		required_kind != ((orange_count != 0U) ? 1U : 2U))
		return 0U;

	/* 首绿送达前只允许单个绿色，不能混入任何其他物块。 */
	if (task_home_first_green_flag != 0U)
		return (green_count == 1U && orange_count == 0U && black_count == 0U) ? 1U : 0U;

	/* 后续橙色只能单独一个；没有橙色时允许非空的黑绿组合。 */
	if (orange_count != 0U)
		return (orange_count == 1U && black_count == 0U && green_count == 0U) ? 1U : 0U;
	if (black_count + green_count != 0U)
		return 1U;

	/* 抓取末尾仅有单个黑色时，后续空爪仍继续回家；其余空爪返回寻找物块。 */
	return (judge_flag == (1U << CAM_JUDGE_BLACK_SHIFT)) ? 1U : 0U;
}

/**
 * @brief 优先用雷达定向，超时由 IMU 转向安全区，随后视觉精定位并放置物块。
 * @param 无。
 * @return 无。
 */
void Task_FindHome(void)
{
	/* 回家状态和安全区放置航向。 */
	static uint8_t home_state;
	const float placement_angle = (mode_safe_angle == 1U) ? -90.0f : 90.0f;

	/* 雷达定位的跨周期采样、等待计时和目标航向。 */
	static uint8_t radar_count;
	static uint8_t radar_wait_started_flag;
	static uint32_t radar_wait_begin_ms;
	static float radar_x_sum;
	static float radar_y_sum;
	static float radar_heading;
	uint8_t radar_ready_flag = 0U;

	/* 定向后的直行和视觉对准记录。 */
	static uint8_t skip_forward_flag;
	static uint8_t forward_count;
	static uint8_t aligned_count;
	static uint8_t lost_count;

	/* 搬运复核的跨帧判断记录。 */
	static uint16_t home_judge;
	static uint8_t judge_same_count;
	static Cam_JudgeRegions final_judge;
	static uint16_t final_judge_wait_count;
	static uint8_t final_judge_same_count;
	static uint8_t final_center_same_count;
	static uint16_t final_clean_count;
	static uint16_t final_clean_duration;
	static float final_clean_speed;
	static uint8_t final_push_required_flag;
	static uint8_t final_push_count;
	float home_angle_error;
	float home_rotation_speed = 0.0f;
	uint8_t home_heading_aligned_flag = 0U;

	/* 搬车时丢弃在途回家状态，下次从雷达定向开始。 */
	if (task_restart_wait_flag != 0U)
	{
		home_state = 0U;
		radar_count = 0U;
		radar_wait_started_flag = 0U;
		radar_x_sum = 0.0f;
		radar_y_sum = 0.0f;
		radar_heading = 0.0f;
		skip_forward_flag = 0U;
		forward_count = 0U;
		aligned_count = 0U;
		lost_count = 0U;
		home_judge = 0U;
		judge_same_count = 0U;
		final_judge_wait_count = 0U;
		final_judge_same_count = 0U;
		final_center_same_count = 0U;
		final_clean_count = 0U;
		final_push_required_flag = 0U;
		final_push_count = 0U;
		return;
	}

	/* 回程见到新的安全区坐标时，由精定位在本周期直接消费该帧。 */
	if (home_state == 32U && task_target_fresh_flag != 0U)
	{
		aligned_count = 0U;
		home_state = 20U;
	}

	/* 精定位前，用物块判断 1 复核雷达采样、转向和直行期间的爪内物块。 */
	if (home_state == 0U || home_state == 10U || home_state == 11U)
	{
		uint16_t new_judge;

		/* 只累计相同的新判断帧，缺帧时保留当前计数。 */
		if (Cam_Judge_Take(&new_judge) != 0U)
		{
			if (judge_same_count != 0U && home_judge == new_judge)
				judge_same_count++;
			else
			{
				home_judge = new_judge;
				judge_same_count = 1U;
			}

			/* 非法组合切换到异常状态并当周期停车，合法时重新累计下一组。 */
			if (judge_same_count >= TASK_JUDGE_STABLE_FRAME_COUNT)
			{
				if (Task_HomeJudgeValid(home_judge, 0U) == 0U)
					home_state = (home_judge == 0U) ? 91U : 92U;
				judge_same_count = 0U;
			}
		}
	}

	/* 停车收集十帧有效雷达定位，缺帧或无效帧时保留已收集的坐标。 */
	if (home_state == 0U)
	{
		uint16_t position[CAM_POSITION_SIZE];

		if (Cam_Radar_Take(position) != 0U)
		{
			float center_position[CAM_POSITION_SIZE];

			/* 按本帧取样时的航向补偿前置雷达安装偏移。 */
			Task_RadarToCenter(position, center_position);
			radar_count++;
			/* 仅累加末尾有效定位帧。 */
			if (radar_count > TASK_RADAR_SAMPLE_COUNT - TASK_RADAR_AVERAGE_COUNT)
			{
				radar_x_sum += center_position[0];
				radar_y_sum += center_position[1];
			}
		}

		/* 用末尾有效帧均值计算雷达航向，平均位置与目标重合时继续停车取样。 */
		if (radar_count >= TASK_RADAR_SAMPLE_COUNT)
		{
			const float safe_y = (mode_safe_angle == 1U) ? TASK_SAFE_ZONE_CENTER_OFFSET_MM :
			                     TASK_FIELD_SIZE_MM - TASK_SAFE_ZONE_CENTER_OFFSET_MM;
			const float offset_x = TASK_FIELD_CENTER_X_MM -
			                       (float)radar_x_sum / TASK_RADAR_AVERAGE_COUNT;
			const float average_y = (float)radar_y_sum / TASK_RADAR_AVERAGE_COUNT;
			const float offset_y = safe_y - average_y;

			/* 红区在上半场、蓝区在下半场时，转向后直接交给摄像头。 */
			skip_forward_flag = ((mode_safe_angle == 1U && average_y <= TASK_FIELD_CENTER_Y_MM) ||
			                     (mode_safe_angle == 2U && average_y >= TASK_FIELD_CENTER_Y_MM));

			if (offset_x != 0.0f || offset_y != 0.0f)
			{
				radar_heading = atan2f(offset_y, offset_x) * (180.0f / TASK_PI);
				radar_ready_flag = 1U;
			}
			radar_x_sum = 0.0f;
			radar_y_sum = 0.0f;
			radar_count = 0U;
		}
	}

	/* 连续缺帧达到阈值时复用回家重找状态，新坐标清零计数。 */
	if (home_state == 20U)
	{
		if (task_target_fresh_flag != 0U)
			lost_count = 0U;
		else if (++lost_count >= TASK_HOME_LOST_COUNT)
			home_state = 90U;
	}

	/* 精定位等到第一帧有效坐标和有效目标类型后才开始运动。 */
	if (home_state == 20U && ((target_x == 0U && target_y == 0U) ||
	    (target_kind != 1U && target_kind != 2U)))
	{
		aligned_count = 0U;
		Task_Motor_Flag(0, 0, 0);
		test_flag2 = home_state;
		return;
	}

	/* 精定位及横推往返期间持续用角度 PID 保持放置航向。 */
	if (home_state == 20U || home_state == 31U || home_state == 32U)
	{
		home_angle_error = Task_GetAngleError(placement_angle, angle);
		PID_angle.target = angle + home_angle_error;
		PID_angle.actual_current = angle;
		PID_Update(&PID_angle);
		if (PID_IsWithinDeadzone(&PID_angle) != 0U)
		{
			home_heading_aligned_flag = 1U;
			PID_angle.error_int = 0.0f;
			PID_angle.error_current = 0.0f;
			PID_angle.error_past = 0.0f;
			PID_angle.dif_out = 0.0f;
			PID_angle.out = 0.0f;
		}
		else
		{
			if (home_state == 20U)
				aligned_count = 0U;
			home_rotation_speed = -PID_angle.out;
		}
	}

	switch (home_state)
	{
		case 0U: /* 停车等待雷达定向。 */
		{
			const uint32_t now_ms = HAL_GetTick();

			/* 从本次进入等待状态开始计时，有效采样完成时优先用雷达。 */
			Task_Motor_Flag(0, 0, 0);
			if (radar_wait_started_flag == 0U)
			{
				radar_wait_begin_ms = now_ms;
				radar_wait_started_flag = 1U;
			}
			if (radar_ready_flag != 0U)
			{
				home_state = 10U;
			}
			else if ((uint32_t)(now_ms - radar_wait_begin_ms) >= TASK_HOME_RADAR_TIMEOUT_MS)
			{
				/* 雷达超时后对准安全区固定航向，转到位即交给摄像头。 */
				radar_heading = placement_angle;
				skip_forward_flag = 1U;
				home_state = 10U;
			}
			break;
		}

		case 10U: /* 用 IMU 航向 PID 转到目标角度。 */
			/* 转向完成后，根据定向结果选择摄像头接管时机。 */
			if (Task_TurnToAngle(radar_heading) != 1U)
				break;
			forward_count = 0U;
			if (skip_forward_flag == 0U)
			{
				Task_Motor_Flag(0, TASK_SPEED_Y301, 0);
				home_state = 11U;
				break;
			}

			/* 已在安全区半场或采用超时航向时，当周期交给摄像头。 */
			/* fall through */
		case 11U: /* 交给摄像头，另一半场先完成固定直行。 */
			/* 清掉旧坐标，启用安全区坐标更新并直接进入精定位。 */
			if (skip_forward_flag != 0U || ++forward_count >= TASK_HOME_FORWARD_COUNT)
			{
				uint16_t previous_position[CAM_POSITION_SIZE];

				Task_Motor_Flag(0, 0, 0);
				(void)Cam_SafeZone_Take(previous_position);
				target_x = 0U;
				target_y = 0U;
				aligned_count = 0U;
				task_target_fresh_flag = 0U;
				target_colour = 4U;
				home_state = 20U;
			}
			break;

		case 20U: /* 按目标种类执行双轴精定位。 */
			/* 缺帧时保留 XY 平移指令，只用角度 PID 更新 W 轴修正。 */
			if (task_target_fresh_flag == 0U)
			{
				Task_Motor_Flag(speed_x, speed_y, home_rotation_speed);
				break;
			}
			task_target_fresh_flag = 0U;
		{
			const int aim_x = (target_kind == 2U) ? CAM_SAFETY_X21 : CAM_SAFETY_X22;
			float approach_x;
			float approach_y;

			/* 将安全区目标像素与当前像素输入对应轴 PID。 */
			PID_home_x.target = (float)aim_x;
			PID_home_x.actual_current = (float)target_x;
			PID_Update(&PID_home_x);
			PID_home_y.target = (float)CAM_SAFETY_Y2;
			PID_home_y.actual_current = (float)target_y;
			PID_Update(&PID_home_y);

			/* X 轴沿用原电机方向，Y 轴输出方向与 PID 误差一致。 */
			approach_x = -PID_home_x.out;
			approach_y = PID_home_y.out;
			Task_Motor_Flag(approach_x, approach_y, home_rotation_speed);

			/* X、Y、W 同帧到位才累计，达到帧数阈值后开始前方复核。 */
			if (PID_IsWithinDeadzone(&PID_home_x) != 0U &&
				PID_IsWithinDeadzone(&PID_home_y) != 0U &&
				home_heading_aligned_flag != 0U)
				aligned_count++;
			else
				aligned_count = 0U;
			if (aligned_count >= TASK_SAFE_ZONE_FINAL_ALIGN_COUNT)
			{
				Cam_JudgeRegions stale_judge;

				/* 停车并丢弃对齐前的判断，复核只使用对齐后的新帧。 */
				Task_Motor_Flag(0, 0, 0);
				(void)Cam_JudgeRegions_Take(&stale_judge);
				aligned_count = 0U;
				judge_same_count = 0U;
				final_judge_wait_count = 0U;
				final_judge_same_count = 0U;
				final_center_same_count = 0U;
				home_state = 30U;
			}
			break;
		}

		case 30U: /* 精定位到位后复核车前三个区域的物块。 */
		{
			Cam_JudgeRegions new_judge;
			uint8_t left_valid_flag;
			uint8_t right_valid_flag;
			uint8_t left_outer_flag;
			uint8_t push_left_flag;
			uint8_t push_outer_flag;

			/* 停车等待完整新帧，超时后重新寻找安全区。 */
			Task_Motor_Flag(0, 0, 0);
			if (++final_judge_wait_count >= TASK_JUDGE2_TIMEOUT_COUNT)
			{
				home_state = 90U;
				break;
			}
			if (Cam_JudgeRegions_Take(&new_judge) == 0U)
				break;

			/* 中央区域独立累计稳定帧，非法时优先后退并返回抓取。 */
			if (final_center_same_count == 0U || new_judge.center != final_judge.center)
				final_center_same_count = 1U;
			else if (final_center_same_count < TASK_JUDGE_STABLE_FRAME_COUNT)
				final_center_same_count++;
			if (final_center_same_count >= TASK_JUDGE_STABLE_FRAME_COUNT)
			{
				uint8_t confirmed_kind;

				/* 中央组合先通过首绿及数量规则，再用于确认投放类型。 */
				if (Task_HomeJudgeValid(new_judge.center, 0U) == 0U)
				{
					Task_Motor_Flag(0, -TASK_SPEED_Y303, 0);
					home_state = 33U;
					break;
				}

				/* 空框放行时沿用原类型；换投放位时清除旧坐标并重新对准。 */
				confirmed_kind = (CAM_JUDGE_COUNT(new_judge.center, CAM_JUDGE_ORANGE_SHIFT) != 0U) ? 1U : 2U;
				if (new_judge.center != 0U && confirmed_kind != target_kind)
				{
					target_kind = confirmed_kind;
					target_x = 0U;
					target_y = 0U;
					task_target_fresh_flag = 0U;
					lost_count = 0U;
					home_state = 20U;
					break;
				}
			}

			/* 横推及前推要等三区同时稳定。 */
			if (final_judge_same_count == 0U || new_judge.center != final_judge.center ||
				new_judge.left != final_judge.left || new_judge.right != final_judge.right)
				final_judge_same_count = 1U;
			else
				final_judge_same_count++;
			final_judge = new_judge;
			if (final_judge_same_count < TASK_JUDGE_STABLE_FRAME_COUNT)
				break;

			/* 每种颜色每区最多四块，三区相加也不会进位到相邻颜色。 */
			if (Task_HomeJudgeValid(final_judge.center + final_judge.left + final_judge.right, target_kind) != 0U)
			{
				/* 锁定稳定三区快照中的黑绿物块，供推进状态使用。 */
				final_push_required_flag = (CAM_JUDGE_COUNT(final_judge.left, CAM_JUDGE_BLACK_SHIFT) +
					CAM_JUDGE_COUNT(final_judge.center, CAM_JUDGE_BLACK_SHIFT) +
					CAM_JUDGE_COUNT(final_judge.right, CAM_JUDGE_BLACK_SHIFT) +
					CAM_JUDGE_COUNT(final_judge.left, CAM_JUDGE_GREEN_SHIFT) +
					CAM_JUDGE_COUNT(final_judge.center, CAM_JUDGE_GREEN_SHIFT) +
					CAM_JUDGE_COUNT(final_judge.right, CAM_JUDGE_GREEN_SHIFT) != 0U) ? 1U : 0U;
				home_state = 40U;
				break;
			}

			/* 单侧可解决时选该侧，两侧都可行或都需要清理时先推外侧。 */
			left_valid_flag = Task_HomeJudgeValid(final_judge.center + final_judge.right, target_kind);
			right_valid_flag = Task_HomeJudgeValid(final_judge.center + final_judge.left, target_kind);
			left_outer_flag = (target_kind == 2U) ? 1U : 0U;
			push_left_flag = (left_valid_flag == right_valid_flag) ? left_outer_flag : left_valid_flag;
			push_outer_flag = (push_left_flag == left_outer_flag) ? 1U : 0U;
			final_clean_speed = (push_outer_flag != 0U) ? TASK_FINAL_CLEAN_OUT_SPEED : TASK_FINAL_CLEAN_IN_SPEED;
			if (push_left_flag != 0U)
				final_clean_speed = -final_clean_speed;
			final_clean_duration = (push_outer_flag != 0U) ? TASK_FINAL_CLEAN_OUT_COUNT : TASK_FINAL_CLEAN_IN_COUNT;
			final_clean_count = 0U;
			home_state = 31U;
			break;
		}

		case 31U: /* 只沿 X 轴横推，W 轴继续保持投放航向。 */
			/* 丢弃去程积存的坐标，最后一个横推周期结束后开始回程。 */
			task_target_fresh_flag = 0U;
			Task_Motor_Flag(final_clean_speed, 0, home_rotation_speed);
			if (++final_clean_count >= final_clean_duration)
			{
				final_clean_count = 0U;
				home_state = 32U;
			}
			break;

		case 32U: /* 安全区未出现时，按原时长反向回位。 */
			/* 回程计时结束仍无新坐标时停车，由精定位等待新帧。 */
			if (final_clean_count >= final_clean_duration)
			{
				Task_Motor_Flag(0, 0, 0);
				aligned_count = 0U;
				home_state = 20U;
				break;
			}
			Task_Motor_Flag(-final_clean_speed, 0, home_rotation_speed);
			final_clean_count++;
			break;

		case 33U: /* 区域三非法，完成后退后返回抓取。 */
			/* 沿用投放后撤的速度和持续时间，后撤结束即停车。 */
			if (Task_Delay(TASK_TIME_BACK) != 0U)
			{
				Task_Motor_Flag(0, 0, 0);
				home_state = 91U;
			}
			break;

		case 40U: /* 开闸推进物块。 */
			task_servo_arm_flag = 1U;
			task_motor_flag = 101U;
			final_push_count = 1U;
			home_state = 41U;
			break;

		case 41U: /* 按稳定三区判定重复推进指定次数。 */
			if (Task_Delay(TASK_TIME_PUSH) != 0U)
			{
				/* 黑绿组合按宏累计总推进次数，推进仍使用现有电机动作。 */
				if (final_push_required_flag != 0U && final_push_count < TASK_PUSH_TOTAL_COUNT)
				{
					final_push_count++;
					task_motor_flag = 101U;
				}
				else
				{
					/* 推进完成即记录首绿送达，再按是否有黑绿执行后续动作。 */
					task_home_first_green_flag = 0U;
					if (final_push_required_flag != 0U)
					{
						Task_Motor_Flag(0, TASK_SPEED_Y303, 0);
						home_state = 43U;
					}
					else
					{
						Task_Motor_Flag(0, -TASK_SPEED_Y303, 0);
						home_state = 42U;
					}
				}
			}
			break;

		case 42U: /* 普通组合后退完成后旋转。 */
			if (Task_Delay(TASK_TIME_BACK) != 0U)
			{
				Task_Motor_Flag(0, 0, TASK_SPEED_W303);
				home_state = 50U;
			}
			break;

		case 43U: /* 前进完成后按专用参数后退。 */
			if (Task_Delay(TASK_TIME_PUSH) != 0U)
			{
				Task_Motor_Flag(0, -TASK_SPEED_Y304, 0);
				home_state = 44U;
			}
			break;

		case 44U: /* 专用后退完成后再次前进。 */
			if (Task_Delay(TASK_TIME_BACK_PUSH) != 0U)
			{
				Task_Motor_Flag(0, TASK_SPEED_Y303, 0);
				home_state = 45U;
			}
			break;

		case 45U: /* 最后一次前进完成后旋转。 */
			if (Task_Delay(TASK_TIME_PUSH) != 0U)
			{
				Task_Motor_Flag(0, 0, TASK_SPEED_W303);
				home_state = 50U;
			}
			break;

		case 50U: /* 放置完成，关闸。 */
		case 90U: /* 精定位缺帧或三区复核超时，重新寻找安全区。 */
		case 91U: /* 空爪，重新寻物。 */
		case 92U: /* 非空非法组合，分离重整。 */
			/* 放置完成时关闸，其余情况停车并按原因设置寻物通知。 */
			if (home_state == 50U)
			{
				task_servo_arm_flag = 2U;
				final_push_required_flag = 0U;
				final_push_count = 0U;
			}
			else
			{
				Task_Motor_Flag(0, 0, 0);
				task_home_search_flag = (home_state == 91U) ? 1U : 0U;
				task_home_realign_flag = (home_state == 92U) ? 1U : 0U;
			}

			/* 清除本次定位数据，重新寻找安全区时从雷达采样开始。 */
			target_colour = 0U;
			target_x = 0U;
			target_y = 0U;
			task_target_fresh_flag = 0U;
			radar_x_sum = 0.0f;
			radar_y_sum = 0.0f;
			radar_count = 0U;
			radar_wait_started_flag = 0U;
			skip_forward_flag = 0U;
			forward_count = 0U;
			aligned_count = 0U;
			lost_count = 0U;
			judge_same_count = 0U;
			mode_state = (home_state == 90U) ? 2U : 1U;
			home_state = 0U;
			break;
	}
	test_flag2 = home_state;
}

/* ==================== 发车前设置 ==================== */
/**
 * @brief 保存出发点并按蓝牙约定同步软件航向。
 * @param zone 出发点编号，范围为 1 至 4。
 * @return 无。
 */
static void Task_SetStartZone(uint8_t zone)
{
	/* 一号、二号点面向正九十度，三号、四号点面向负九十度。 */
	task_start_zone = zone;
	IMU_M0_SetYaw((float)Task_GetStartYaw(zone));
	angle = IMU_M0_GetYaw();
}

/**
 * @brief 在两个场地参数均有效时执行按键和蓝牙共用的发车流程。
 * @param 无。
 * @return 无。
 */
static void Task_RequestStart(void)
{
	/* 检查出发点与安全区均已选定。 */
	if (task_restart_wait_flag == 0U && task_start_zone >= 1U && task_start_zone <= 4U &&
	    (mode_safe_angle == 1U || mode_safe_angle == 2U))
	{
		/* 解除急停锁定，通知定位设备并沿用原有启动等待。 */
		if (task_start_flag == 0U)
		{
			mode_state = 0U;
		}
		task_start_flag = 1U;
		motor_emergency_stop_flag = 0U;
		Uart_Printf(&huart6, "[init,%d]", task_start_zone);
		HAL_Delay(100U);
	}
}

/**
 * @brief 消费板载按键事件，显示场地参数并处理发车请求。
 * @param 无。
 * @return 无。
 */
void Task_PreStart(void)
{
	/* 发车后退出配置，禁止按键改写本轮参数。 */
	if (task_start_flag != 0U)
	{
		return;
	}

	/* PD10 选择出发区，PD9 选择安全区；同时按键时先处理参数。 */
	if (Key_Check(KEY_3, KEY_DOWN) != 0U)
	{
		Task_SetStartZone((task_start_zone >= 4U) ? 1U : (uint8_t)(task_start_zone + 1U));
		Task_ShowStartConfig();
	}
	if (Key_Check(KEY_2, KEY_DOWN) != 0U)
	{
		mode_safe_angle = (mode_safe_angle == 1U) ? 2U : 1U;
		Task_ShowStartConfig();
	}

	/* PD8 使用当前显示的配置请求发车。 */
	if (Key_Check(KEY_1, KEY_DOWN) != 0U)
	{
		Task_RequestStart();
	}
}

/* ==================== 任务主流程 ==================== */
/**
 * @brief 停车并清除已中断的任务，保留场地配置和已完成的首绿进度。
 * @param 无。
 * @return 无。
 */
static void Task_ResetForRestart(void)
{
	/* 立即停止底盘，撤销尚未执行的电机与舵机动作。 */
	task_motor_flag = 0U;
	task_servo_arm_flag = 0U;
	speed_x = 0.0f;
	speed_y = 0.0f;
	speed_w = 0.0f;
	MotorM370_SetSpeeds(0.0f, 0.0f, 0.0f);
	if (task_start_flag == 0U) return;

	/* 等待标志已置位，三个子任务只清除自己的状态后立即返回。 */
	Task_Start();
	Task_FineTarget();
	Task_FindHome();
	(void)Task_Delay(0U);
	Task_ResetTurn();
	IMU_M0_ResetTurnOneCircle();

	/* 清除任务间的目标快照和未消费的回家请求。 */
	target_colour = 0U;
	target_kind = 0U;
	target_x = 0U;
	target_y = 0U;
	task_target_idx = 1U;
	task_target_fresh_flag = 0U;
	judge_flag = 0U;
	task_home_realign_flag = 0U;
	task_home_search_flag = 0U;
	task_home_first_green_flag = 0U;
	Cam_ClearData();
}

/**
 * @brief 处理找物块时的 CAM 脱困和复位请求，恢复期间暂停任务分发。
 * @param 无。
 * @return 本次暂停分发返回一，否则返回零。
 */
static uint8_t Task_Restart(void)
{
	static uint8_t restart_delay_flag;
	static uint32_t restart_begin_ms;
	static uint8_t escape_active_flag;
	static uint8_t escape_moving_flag;
	static uint32_t escape_begin_ms;

	/* 消费主循环内发布的状态，两个异常只在找物块阶段触发。 */
	if (task_restart_fresh_flag != 0U)
	{
		task_restart_fresh_flag = 0U;
		if (task_restart_wait_flag != 0U ||
		    (task_start_flag != 0U && mode_state == 1U))
		{
			if (task_restart_value == CAM_STATUS_RESET)
			{
				/* 复位优先于脱困，立即停车，同一次搬车只清理任务一次。 */
				escape_moving_flag = 0U;
				escape_active_flag = 0U;
				restart_delay_flag = 0U;
				if (task_restart_wait_flag == 0U)
				{
					task_restart_wait_flag = 1U;
					Task_ResetForRestart();
				}
			}
			else if (task_restart_wait_flag != 0U)
			{
				/* 等待复位时只用首个有效零值启动倒计时。 */
				if (task_restart_value != CAM_STATUS_NORMAL)
					restart_delay_flag = 0U;
				else if (restart_delay_flag == 0U)
				{
					restart_begin_ms = HAL_GetTick();
					restart_delay_flag = 1U;
				}
			}
			else if (task_restart_value == CAM_STATUS_STUCK && escape_active_flag == 0U)
			{
				/* 锁定本次脱困，急停期间保持停车。 */
				escape_active_flag = 1U;
				if (motor_emergency_stop_flag == 0U)
				{
					escape_moving_flag = 1U;
					escape_begin_ms = HAL_GetTick();
					Task_Motor_Flag(0.0f, -TASK_ESCAPE_REVERSE_SPEED_MM_S, 0.0f);
				}
			}
		}
	}

	/* 倒车满一秒或遇到急停后停车，最近一次有效状态为零时才恢复原任务。 */
	if (escape_active_flag != 0U)
	{
		if (escape_moving_flag != 0U &&
		    (motor_emergency_stop_flag != 0U ||
		     (uint32_t)(HAL_GetTick() - escape_begin_ms) >= TASK_ESCAPE_REVERSE_MS))
		{
			escape_moving_flag = 0U;
			Task_Motor_Flag(0.0f, 0.0f, 0.0f);
		}
		if (escape_moving_flag == 0U && task_restart_value == CAM_STATUS_NORMAL)
			escape_active_flag = 0U;
		return 1U;
	}

	/* 两秒后对齐航向，下一拍才分派发车动作。 */
	if (restart_delay_flag != 0U && (uint32_t)(HAL_GetTick() - restart_begin_ms) >= TASK_RESTART_DELAY_MS)
	{
		restart_delay_flag = 0U;
		task_restart_wait_flag = 0U;
		task_servo_arm_flag = 0U;
		if (task_start_flag != 0U)
		{
			Cam_ClearData();
			Task_SetStartZone(task_start_zone);
			mode_state = 0U;
		}
		return 1U;
	}
	return task_restart_wait_flag;
}

/**
 * @brief 检测找物块时的雷达坐标停滞，触发后以雷达闭环回到场地中心。
 * @param enabled_flag 一为找物块控制周期，零为清除检测和居中状态。
 * @return 本周期由居中流程接管时返回一，否则返回零。
 */
static uint8_t Task_Recenter(uint8_t enabled_flag)
{
	static uint8_t recenter_active_flag;
	static uint16_t still_count;
	static uint16_t reference_position[CAM_POSITION_SIZE];

	/* 退出找物块、急停或 CAM 异常时放弃本次窗口及居中动作。 */
	if (enabled_flag == 0U || task_restart_value != CAM_STATUS_NORMAL)
	{
		recenter_active_flag = 0U;
		still_count = 0U;
		return 0U;
	}

	if (recenter_active_flag == 0U)
	{
		uint16_t position[CAM_POSITION_SIZE];
		int32_t delta_x;
		int32_t delta_y;

		/* 只观察待消费的新快照，寻物状态仍可正常读取同一帧。 */
		if (Cam_Radar_Peek(position) == 0U || (speed_x == 0.0f && speed_y == 0.0f && speed_w == 0.0f))
		{
			still_count = 0U;
			return 0U;
		}

		/* 相对窗口首帧比较两轴，避免缓慢累积的位移被误判成静止。 */
		delta_x = (int32_t)position[0] - (int32_t)reference_position[0];
		delta_y = (int32_t)position[1] - (int32_t)reference_position[1];
		if (still_count == 0U ||
		    delta_x < -TASK_RECENTER_POSITION_DELTA_MM || delta_x > TASK_RECENTER_POSITION_DELTA_MM ||
		    delta_y < -TASK_RECENTER_POSITION_DELTA_MM || delta_y > TASK_RECENTER_POSITION_DELTA_MM)
		{
			reference_position[0] = position[0];
			reference_position[1] = position[1];
			still_count = 0U;
		}
		if (++still_count < TASK_RECENTER_STILL_COUNT)
			return 0U;

		/* 交出底盘控制权，同时清除旧寻物动作的公共延时和转向状态。 */
		still_count = 0U;
		recenter_active_flag = 1U;
		(void)Task_Delay(0U);
		Task_ResetTurn();
	}

	/* 沿用发车的居中算法，缺帧时保持上一条运动指令。 */
	if (Task_MoveToRadarPoint(TASK_FIELD_CENTER_X_MM, TASK_FIELD_CENTER_Y_MM) != 0U)
	{
		/* 到位后停车，下一周期从寻物入口重新开始。 */
		recenter_active_flag = 0U;
		task_target_fresh_flag = 0U;
		task_home_search_flag = TASK_RECENTER_SEARCH_REQUEST;
	}
	return 1U;
}

/**
 * @brief 更新异常恢复状态，发车前处理选区，发车后按十毫秒节拍分发动作。
 * @param 无。
 * @return 无。
 */
void Task_Main(void)
{
	/* CAM 每帧解析成功后都会发布异常状态，先记录首帧再消费该通知。 */
	uint8_t cam_first_frame_flag = (task_cam_ready_flag == 0U && task_restart_fresh_flag != 0U);
	uint8_t restart_active_flag = Task_Restart();

	/* 首次收到有效帧时只写入并刷新第四行的 OK。 */
	if (cam_first_frame_flag != 0U)
	{
		task_cam_ready_flag = 1U;
		OLED_ShowString(0, 48, "OK", OLED_8X16);
		OLED_UpdateArea(0, 48, 16U, 16U);
	}

	/* 脱困和复位期间暂停运行中的动作。 */
	if (restart_active_flag != 0U)
	{
		(void)Task_Recenter(0U);
		(void)Task_TakeTimerFlag(&main_timer_flag);
		if (task_start_flag != 0U)
		{
			return;
		}
	}

	/* 主循环先完成发车前设置，下一次调度再开始行驶。 */
	if (task_start_flag == 0U)
	{
		(void)Task_Recenter(0U);
		Task_PreStart();
		return;
	}

	/* 急停时保留当前任务入口，等待人工解除。 */
	if (motor_emergency_stop_flag != 0U)
	{
		(void)Task_Recenter(0U);
		(void)Task_TakeTimerFlag(&main_timer_flag);
		return;
	}

	/* 按运行阶段分发动作，发车完成后由子任务切换模式。 */
	if (Task_TakeTimerFlag(&main_timer_flag) == 0U)return;
	if (Task_Recenter((mode_state == 1U) ? 1U : 0U) != 0U)
		return;
	switch (mode_state)
	{
		case 0: Task_Start();                   break;
		case 1: Task_FineTarget();              break;
		case 2:	Task_FindHome(); 								break;
	}

	test_flag1 = mode_state;
}

/* ==================== 蓝牙通信 ==================== */
/**
 * @brief  蓝牙数据发送任务，通过串口发送系统时间和传感器数据
 * @param  无
 * @return 无
 */
void Task_BLE_Tx(void)
{
	// 检查定时标志位
	if (Task_TakeTimerFlag(&BLE_Tx_timer_flag) == 0U)return;

		Uart_Printf(&huart1, "t=%lu m=%d s=%d side=%d angle=%.2f %d\n",
			(unsigned long)Task_GetTickMs(), test_flag1, test_flag2, mode_safe_angle, angle, test_flag3);
}

/**
 * @brief 在主循环执行串口接收层识别出的蓝牙命令。
 * @param 无。
 * @return 无。
 */
void Task_BLE_Rx(void)
{
	const Uart_RxBleCommand command = Uart_RxTakeBleCommand();

	/* 执行已识别的启动、选区及执行器命令。 */
	switch (command)
	{
		case UART_RX_BLE_START:
			Task_RequestStart();
			break;

		case UART_RX_BLE_SIDE_LEFT:
		case UART_RX_BLE_SIDE_RIGHT:
			/* 起跑前记录安全区颜色。 */
			if (task_start_flag == 0U)
			{
				mode_safe_angle = (command == UART_RX_BLE_SIDE_LEFT) ? 1U : 2U;
				Task_ShowStartConfig();
			}
			break;

		case UART_RX_BLE_START_ZONE_1:
		case UART_RX_BLE_START_ZONE_2:
		case UART_RX_BLE_START_ZONE_3:
		case UART_RX_BLE_START_ZONE_4:
			/* 起跑前按出发区设定软件航向，并同步任务角度。 */
			if (task_start_flag == 0U)
			{
				Task_SetStartZone((uint8_t)(command - UART_RX_BLE_START_ZONE_1 + 1U));
				Task_ShowStartConfig();
			}
			break;

		case UART_RX_BLE_STOP:
			/* 收到急停后立即停止三路电机，并锁定后续自动驱动。 */
			motor_emergency_stop_flag = 1;
			task_motor_flag = 0;
			MotorM370_SetSpeeds(0.0f, 0.0f, 0.0f);
			break;

		case UART_RX_BLE_FREE:
			/* 使用零地址广播解除所有电机的堵转保护。 */
			X_V2_Reset_Clog_Pro(0U);
			break;

		case UART_RX_BLE_OPEN:
			task_servo_arm_flag = 1;
			break;

		case UART_RX_BLE_CLOSE:
			task_servo_arm_flag = 2;
			break;

		default:
			break;
	}
}

/* ==================== 传感器与调试 ==================== */
/**
 * @brief 读取传感器数据并更新当前目标坐标。
 * @param 无
 * @return 无
 */
void Task_Sensor(void)
{
	uint16_t target_data[CAM_POSITION_SIZE];
	uint8_t restart_value;

	/* 按定时节拍读取摄像头与航向角数据。 */
	if (Task_TakeTimerFlag(&sensor_timer_flag) == 0U)return;

	Cam_ReadPositoion();
	/* 只把完整有效帧的异常状态交给主任务，丢帧时保持原有通知。 */
	if (Cam_Reset_Take(&restart_value) != 0U)
	{
		task_restart_value = restart_value;
		task_restart_fresh_flag = 1U;
	}
	angle = IMU_M0_GetYaw();

	Uart_Printf(&huart6, "[%.2f]",angle);

	/* 未指定目标时不更新目标坐标。 */
	if (target_colour == 0)return;

	/* 按锁定的颜色和目标编号原子取得完整快照，未收到新数据时保持原坐标。 */
	if (Task_TargetTake(target_colour, task_target_idx, target_data) == 0U)return;
	/* 有效快照覆盖缓存，通知保留到任务消费或切换目标。 */
	target_x = target_data[0];
	target_y = target_data[1];
	task_target_fresh_flag = 1U;
}

/**
 * @brief 按十毫秒节拍用安全区纵坐标调试前后方向 PID。
 * @param 无。
 * @return 无。
 */
void Task_Test(void)
{
	uint16_t position[CAM_POSITION_SIZE];
	float current;

	/* 消费十毫秒节拍，正式任务跟踪安全区时由其读取坐标。 */
	if (Task_TakeTimerFlag(&test_time10ms_flag) == 0U)return;
	if (target_colour == 4U || Cam_SafeZone_Take(position) == 0U)return;

	/* 用最新有效纵坐标计算前后速度。 */
	current = (float)position[1];
	speed_x = 0;
	speed_y = PID_Test_Calculate(current);
	speed_w = 0;
	task_motor_flag = 100;
	if (Task_TakeTimerFlag(&test_time100ms_flag) != 0U)
	{
		PID_Test_Bluetooth_Tx();
	}

}
