#include "Servo.h"

/* PD12 对应的 TIM4_CH1 舵机对象。 */
Servo_t Servo1 = {&htim4, TIM_CHANNEL_1, SERVO_CENTER_PULSE_US};

/* PD13 对应的 TIM4_CH2 舵机对象。 */
Servo_t Servo3 = {&htim4, TIM_CHANNEL_2, SERVO_CENTER_PULSE_US};

/* PD14 对应的 TIM4_CH3 舵机对象。 */
Servo_t Servo2 = {&htim4, TIM_CHANNEL_3, SERVO_CENTER_PULSE_US};

/* PD15 对应的 TIM4_CH4 舵机对象。 */
Servo_t Servo4 = {&htim4, TIM_CHANNEL_4, SERVO_CENTER_PULSE_US};

/**
 * @brief 判断 PWM 通道是否有效。
 * @param channel 待检查的 PWM 通道。
 * @return 有效返回 1，无效返回 0。
 */
static uint8_t Servo_IsChannelValid(uint32_t channel)
{
	/* 仅允许 HAL 定义的四个 PWM 通道。 */
	if ((channel != TIM_CHANNEL_1) && (channel != TIM_CHANNEL_2) &&
		(channel != TIM_CHANNEL_3) && (channel != TIM_CHANNEL_4))
	{
		return 0U;
	}

	return 1U;
}

/**
 * @brief 将角度限制在舵机允许范围内。
 * @param angle_deg 输入角度，单位：度。
 * @return 限幅后的角度。
 */
static float Servo_LimitAngle(float angle_deg)
{
	/* 将小于最小值的角度限制为最小值。 */
	if (angle_deg < SERVO_MIN_ANGLE_DEG)
	{
		return SERVO_MIN_ANGLE_DEG;
	}

	/* 将大于最大值的角度限制为最大值。 */
	if (angle_deg > SERVO_MAX_ANGLE_DEG)
	{
		return SERVO_MAX_ANGLE_DEG;
	}

	return angle_deg;
}

/**
 * @brief 将脉宽限制在舵机允许范围内。
 * @param pulse_us 输入高电平脉宽，单位：微秒。
 * @return 限幅后的高电平脉宽。
 */
static uint16_t Servo_LimitPulse(uint16_t pulse_us)
{
	/* 将小于最小值的脉宽限制为最小值。 */
	if (pulse_us < SERVO_MIN_PULSE_US)
	{
		return SERVO_MIN_PULSE_US;
	}

	/* 将大于最大值的脉宽限制为最大值。 */
	if (pulse_us > SERVO_MAX_PULSE_US)
	{
		return SERVO_MAX_PULSE_US;
	}

	return pulse_us;
}

/**
 * @brief 将舵机角度换算为 PWM 高电平脉宽。
 * @param angle_deg 已限幅的角度，单位：度。
 * @return 对应的高电平脉宽，单位：微秒。
 */
static uint16_t Servo_AngleToPulse(float angle_deg)
{
	float pulse_us;

	/* 沿用旧驱动：零度为一千微秒，一百八十度为两千微秒。 */
	pulse_us = (angle_deg * (float)(SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US) /
				SERVO_MAX_ANGLE_DEG) + (float)SERVO_MIN_PULSE_US;

	return (uint16_t)(pulse_us + 0.5f);
}

/**
 * @brief 初始化舵机并设置初始角度。
 * @param servo 待初始化的舵机对象。
 * @param angle_deg 初始角度，单位：度。
 * @return 无。
 */
void Servo_Init(Servo_t *servo, float angle_deg)
{
	/* 检查舵机对象、定时器句柄和 PWM 通道。 */
	if ((servo == NULL) || (servo->htim == NULL) ||
		(Servo_IsChannelValid(servo->channel) == 0U))
	{
		return;
	}

	/* 启动对应 PWM 通道，启动失败时不更新输出。 */
	if (HAL_TIM_PWM_Start(servo->htim, servo->channel) != HAL_OK)
	{
		return;
	}

	/* 将 PWM 输出设置为指定初始角度。 */
	Servo_SetAngle(servo, angle_deg);
}

/**
 * @brief 设置舵机目标角度。
 * @param servo 待控制的舵机对象。
 * @param angle_deg 目标角度，单位：度。
 * @return 无。
 */
void Servo_SetAngle(Servo_t *servo, float angle_deg)
{
	uint16_t pulse_us;

	/* 检查舵机对象有效性。 */
	if (servo == NULL)
	{
		return;
	}

	/* 限制角度并换算为 PWM 高电平脉宽。 */
	angle_deg = Servo_LimitAngle(angle_deg);
	pulse_us = Servo_AngleToPulse(angle_deg);

	/* 使用换算后的脉宽更新 PWM 输出。 */
	Servo_SetPulseUs(servo, pulse_us);
}

/**
 * @brief 设置舵机 PWM 高电平脉宽。
 * @param servo 待控制的舵机对象。
 * @param pulse_us 目标高电平脉宽，单位：微秒。
 * @return 无。
 */
void Servo_SetPulseUs(Servo_t *servo, uint16_t pulse_us)
{
	/* 检查舵机对象、定时器句柄和 PWM 通道。 */
	if ((servo == NULL) || (servo->htim == NULL) ||
		(Servo_IsChannelValid(servo->channel) == 0U))
	{
		return;
	}

	/* 限制脉宽并写入 PWM 比较寄存器。 */
	pulse_us = Servo_LimitPulse(pulse_us);
	__HAL_TIM_SET_COMPARE(servo->htim, servo->channel, pulse_us);

	/* 保存实际输出的脉宽，供上层读取。 */
	servo->pulse_us = pulse_us;
}
