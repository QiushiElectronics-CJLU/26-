/* 按键事件接口，定时器采样，主循环消费。 */
#ifndef __KEY_H
#define __KEY_H

#include <stdint.h>

/* 兼容原有编号，第四键在当前板级工程中未配置。 */
#define KEY_COUNT 4U
#define KEY_1 0U
#define KEY_2 1U
#define KEY_3 2U
#define KEY_4 3U

/* 按住、按下边沿和松开边沿。 */
#define KEY_HOLD 0x01U
#define KEY_DOWN 0x02U
#define KEY_UP 0x04U
/* 单击、双击、长按和长按连发。 */
#define KEY_SINGLE 0x08U
#define KEY_DOUBLE 0x10U
#define KEY_LONG 0x20U
#define KEY_REPEAT 0x40U

// 检查按键事件，读取后清除非保持事件。
uint8_t Key_Check(uint8_t key_idx, uint8_t event_flag);
// 由一毫秒定时器调用，扫描并记录全部板载按键事件。
void Key_Tick(void);

#endif
