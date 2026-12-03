#ifndef __HAL_GPIO_H__
#define __HAL_GPIO_H__

#include "common_typedef.h"

void hal_gpio_init(void);

/* LED 与低电平触发蜂鸣器控制 */
void hal_led_set(uint8_t on);
void hal_led_toggle(void);
void hal_buzzer_set(uint8_t on);

/* 5ms 周期中断内调用的按键消抖扫描 */
void hal_key_scan_5ms(void);

/* 消费按键边沿事件（读取后自动清零标志） */
uint8_t hal_key_take_short(key_id_t key);
uint8_t hal_key_take_long(key_id_t key);
key_state_t hal_key_get_state(key_id_t key);

#endif /* __HAL_GPIO_H__ */
