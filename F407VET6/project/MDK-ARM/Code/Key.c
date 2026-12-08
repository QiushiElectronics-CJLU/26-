/* 板载按键扫描，采样 CubeMX 配置的引脚并记录消抖后的按键事件。 */
#include "Key.h"
#include "main.h"

typedef enum
{
	KEY_INPUT_WAIT_RELEASE,
	KEY_INPUT_RELEASED,
	KEY_INPUT_PRESSED
} Key_InputState;

typedef enum
{
	KEY_GESTURE_IDLE,
	KEY_GESTURE_PRESSED,
	KEY_GESTURE_WAIT_SECOND,
	KEY_GESTURE_DOUBLE,
	KEY_GESTURE_LONG
} Key_GestureState;

static const struct
{
	GPIO_TypeDef *port;
	uint16_t pin;
} key_pins[] = {
	{key1_GPIO_Port, key1_Pin},
	{key2_GPIO_Port, key2_Pin},
	{key3_GPIO_Port, key3_Pin}
};

static struct
{
	volatile uint8_t event_flag;
	uint8_t debounce_count;
	Key_InputState input_state;
	Key_GestureState gesture_state;
	uint16_t remaining_ms;
} key_data[sizeof(key_pins) / sizeof(key_pins[0])];

/* 以一毫秒为单位的按键消抖、双击、长按及连发阈值。 */
#define KEY_DEBOUNCE_MS 30U
#define KEY_TIME_DOUBLE 200U
#define KEY_TIME_LONG 2000U
#define KEY_TIME_REPEAT 20U

/**
 * @brief 检查按键事件，原子消费非保持事件。
 * @param key_idx 从零开始的按键编号。
 * @param event_flag 要检查的单个事件标志。
 * @return 存在该事件返回一，否则返回零。
 */
uint8_t Key_Check(uint8_t key_idx, uint8_t event_flag)
{
	uint32_t irq_mask;
	uint8_t found_flag;

	/* 未配置的按键没有事件。 */
	if (key_idx >= sizeof(key_pins) / sizeof(key_pins[0]))
	{
		return 0U;
	}

	/* 在同一临界区内读取并清除中断写入的事件。 */
	irq_mask = __get_PRIMASK();
	__disable_irq();
	found_flag = (key_data[key_idx].event_flag & event_flag) != 0U;
	key_data[key_idx].event_flag &= (uint8_t)~(event_flag & (uint8_t)~KEY_HOLD);
	__set_PRIMASK(irq_mask);
	return found_flag;
}

/**
 * @brief 每毫秒扫描一次按键，生成稳定的电平及手势事件。
 * @param 无。
 * @return 无。
 */
void Key_Tick(void)
{
	uint8_t key_idx;

	for (key_idx = 0U; key_idx < sizeof(key_pins) / sizeof(key_pins[0]); ++key_idx)
	{
		Key_InputState sampled_state = (HAL_GPIO_ReadPin(key_pins[key_idx].port, key_pins[key_idx].pin) == GPIO_PIN_RESET)
		                               ? KEY_INPUT_PRESSED : KEY_INPUT_RELEASED;
		uint8_t pressed_flag;

		/* 上电需先稳定松键，随后等待新电平连续稳定再确认边沿。 */
		if (sampled_state == key_data[key_idx].input_state ||
		    (key_data[key_idx].input_state == KEY_INPUT_WAIT_RELEASE && sampled_state == KEY_INPUT_PRESSED))
		{
			key_data[key_idx].debounce_count = 0U;
		}
		else if (++key_data[key_idx].debounce_count >= KEY_DEBOUNCE_MS)
		{
			if (key_data[key_idx].input_state != KEY_INPUT_WAIT_RELEASE)
			{
				if (sampled_state == KEY_INPUT_PRESSED)
				{
					key_data[key_idx].event_flag |= KEY_HOLD | KEY_DOWN;
				}
				else
				{
					key_data[key_idx].event_flag &= (uint8_t)~KEY_HOLD;
					key_data[key_idx].event_flag |= KEY_UP;
				}
			}
			key_data[key_idx].input_state = sampled_state;
			key_data[key_idx].debounce_count = 0U;
		}

		/* 根据稳定电平维护双击、长按和连发计时。 */
		pressed_flag = (key_data[key_idx].input_state == KEY_INPUT_PRESSED);
		if (key_data[key_idx].remaining_ms != 0U)
		{
			--key_data[key_idx].remaining_ms;
		}
		switch (key_data[key_idx].gesture_state)
		{
			case KEY_GESTURE_IDLE:
				if (pressed_flag != 0U)
				{
					key_data[key_idx].remaining_ms = KEY_TIME_LONG;
					key_data[key_idx].gesture_state = KEY_GESTURE_PRESSED;
				}
				break;

			case KEY_GESTURE_PRESSED:
				if (pressed_flag == 0U)
				{
					key_data[key_idx].remaining_ms = KEY_TIME_DOUBLE;
					key_data[key_idx].gesture_state = KEY_GESTURE_WAIT_SECOND;
				}
				else if (key_data[key_idx].remaining_ms == 0U)
				{
					key_data[key_idx].event_flag |= KEY_LONG;
					key_data[key_idx].remaining_ms = KEY_TIME_REPEAT;
					key_data[key_idx].gesture_state = KEY_GESTURE_LONG;
				}
				break;

			case KEY_GESTURE_WAIT_SECOND:
				if (pressed_flag != 0U)
				{
					key_data[key_idx].event_flag |= KEY_DOUBLE;
					key_data[key_idx].gesture_state = KEY_GESTURE_DOUBLE;
				}
				else if (key_data[key_idx].remaining_ms == 0U)
				{
					key_data[key_idx].event_flag |= KEY_SINGLE;
					key_data[key_idx].gesture_state = KEY_GESTURE_IDLE;
				}
				break;

			case KEY_GESTURE_LONG:
				if (pressed_flag == 0U)
				{
					key_data[key_idx].gesture_state = KEY_GESTURE_IDLE;
				}
				else if (key_data[key_idx].remaining_ms == 0U)
				{
					key_data[key_idx].event_flag |= KEY_REPEAT;
					key_data[key_idx].remaining_ms = KEY_TIME_REPEAT;
				}
				break;

			case KEY_GESTURE_DOUBLE:
				if (pressed_flag == 0U)
				{
					key_data[key_idx].gesture_state = KEY_GESTURE_IDLE;
				}
				break;
		}
	}
}
