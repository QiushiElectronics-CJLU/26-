/* M370 默认运动参数与配置类型；速度及角度按驱动器 GearRat 设置解释。 */
#ifndef MOTOR_M370_DATA_H
#define MOTOR_M370_DATA_H

#include <stdint.h>

/* 电机默认地址，零地址保留给广播，不用于单电机对象。 */
#define MOTOR_M370_DEFAULT_ADDR 1U
/* 默认安装方向：零为正常，一为反转。 */
#define MOTOR_M370_DEFAULT_REVERSE 0U
/* 默认电流变化斜率，单位 mA/s。 */
#define MOTOR_M370_DEFAULT_TORQUE_RAMP 0u
/* 默认加速加速度，单位 RPM/s。 */
#define MOTOR_M370_DEFAULT_ACC 0U
/* 默认减速加速度，单位 RPM/s。 */
#define MOTOR_M370_DEFAULT_DEC 0U
/* 默认位置模式速度，单位 RPM。 */
#define MOTOR_M370_DEFAULT_POS_RPM 100.0f
/* 默认立即执行，零为立即执行，一为等待同步触发。 */
#define MOTOR_M370_DEFAULT_SYNC 0U
/* M370 硬件规格最大电流为 3000mA，低于协议允许的 5000mA。 */
#define MOTOR_M370_MAX_CURRENT_MA 3000
/* 本驱动采用手册运动命令规定的最大速度，单位 RPM。 */
#define MOTOR_M370_MAX_RPM 3000.0f
/* 保证 float 乘十后仍小于 2^32 的最大角度，单位度。 */
#define MOTOR_M370_MAX_ANGLE_DEG 429496704.0f

typedef struct
{
    uint8_t addr;              /* 电机地址，范围一到二百五十五。 */
    uint8_t dir_reverse;       /* 安装方向是否反转。 */
    uint16_t torque_ramp;      /* 电流斜率，单位 mA/s，零表示直接给定。 */
    uint16_t acc;              /* 加速加速度，单位 RPM/s。 */
    uint16_t dec;              /* 减速加速度，单位 RPM/s。 */
    float pos_speed_rpm;       /* 位置模式最大速度，单位 RPM。 */
    uint8_t sync;              /* 是否缓存命令并等待同步触发。 */
} MotorM370_Config_t;

typedef enum
{
    MOTOR_M370_MODE_STOP = 0U, /* 停止或初始化状态。 */
    MOTOR_M370_MODE_TORQUE,    /* 力矩电流模式。 */
    MOTOR_M370_MODE_SPEED,     /* 速度模式。 */
    MOTOR_M370_MODE_POSITION   /* 角度模式。 */
} MotorM370_Mode_t;

typedef struct
{
    MotorM370_Config_t config;   /* 本电机的默认参数，可独立于其他电机调整。 */
    MotorM370_Mode_t mode;       /* 最近一次成功发送的控制模式，非实际反馈。 */
    int16_t target_current_ma;   /* 最近发送的力矩电流，单位 mA。 */
    float target_speed_rpm;      /* 最近发送的速度目标，单位 RPM。 */
    float target_angle_deg;      /* 最近发送的绝对目标或相对增量，单位度。 */
} MotorM370_t;

/* 软件默认参数，不会自动写入驱动器非易失存储器。 */
extern const MotorM370_Config_t MotorM370_DefaultConfig;

/* 编号一的电机对象，预置地址一及软件默认参数。 */
extern MotorM370_t motor_m370_1;
/* 编号二的电机对象，预置地址二及软件默认参数。 */
extern MotorM370_t motor_m370_2;
/* 编号三的电机对象，预置地址三及软件默认参数。 */
extern MotorM370_t motor_m370_3;

// 一帧发送编号一、二、三的带符号速度，单位 RPM，成功为一，失败为零
uint8_t MotorM370_SetSpeeds(float speed_1_rpm, float speed_2_rpm, float speed_3_rpm);

// 一帧发送三台电机的带符号速度与每台电机的共同电流上限，单位 RPM、mA，成功为一，失败为零
uint8_t MotorM370_SetSpeedsWithCurrentLimit(float speed_1_rpm, float speed_2_rpm,
                                           float speed_3_rpm, uint16_t max_current_ma);

// 一帧发送编号一、二、三的带符号力矩电流，单位 mA，成功为一，失败为零
uint8_t MotorM370_SetTorques(int16_t current_1_ma, int16_t current_2_ma, int16_t current_3_ma);

#endif
