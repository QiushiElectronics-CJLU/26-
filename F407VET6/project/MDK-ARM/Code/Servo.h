#ifndef __SERVO_H
#define __SERVO_H

#include <stdint.h>
#include "tim.h"

/* 舵机最小控制角度，单位：度。 */
#define SERVO_MIN_ANGLE_DEG 0.0f

/* 舵机最大控制角度，单位：度。 */
#define SERVO_MAX_ANGLE_DEG 180.0f

/* 沿用旧舵机驱动的最小高电平脉宽，单位：微秒。 */
#define SERVO_MIN_PULSE_US 1000U

/* 沿用旧舵机驱动的最大高电平脉宽，单位：微秒。 */
#define SERVO_MAX_PULSE_US 2000U

/* 舵机中位高电平脉宽，单位：微秒。 */
#define SERVO_CENTER_PULSE_US 1500U

/* 舵机对象，保存 PWM 定时器、通道和当前输出脉宽。 */
typedef struct
{
	TIM_HandleTypeDef *htim; /* PWM 定时器句柄。 */
	uint32_t channel;        /* PWM 通道。 */
	uint16_t pulse_us;       /* 当前高电平脉宽，单位：微秒。 */
} Servo_t;

extern Servo_t Servo1; /* PD12，TIM4_CH1。 */
extern Servo_t Servo2; /* PD13，TIM4_CH2。 */
extern Servo_t Servo3; /* PD14，TIM4_CH3。 */
extern Servo_t Servo4; /* PD15，TIM4_CH4。 */

// 初始化舵机并设置初始角度。
void Servo_Init(Servo_t *servo, float angle_deg);

// 设置舵机目标角度。
void Servo_SetAngle(Servo_t *servo, float angle_deg);

// 设置舵机 PWM 高电平脉宽。
void Servo_SetPulseUs(Servo_t *servo, uint16_t pulse_us);

#endif /* __SERVO_H */
