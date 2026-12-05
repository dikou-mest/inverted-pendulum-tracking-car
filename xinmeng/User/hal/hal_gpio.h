/**
 * @file    hal_gpio.h
 * @brief   板载 LED、有源蜂鸣器及 4 路独立按键（5ms 中断消抖+短/长按事件识别）接口
 */
#ifndef __HAL_GPIO_H__
#define __HAL_GPIO_H__

#include "common_typedef.h"

/**
 * @brief 初始化按键状态机，关闭 LED 与蜂鸣器
 */
void hal_gpio_init(void);

/**
 * @brief 控制板载指示 LED (PB15) 亮灭 (1=亮, 0=灭)
 */
void hal_led_set(uint8_t on);

/**
 * @brief 翻转板载指示 LED 状态
 */
void hal_led_toggle(void);

/**
 * @brief 控制低电平触发蜂鸣器 (PA7) 鸣响或静音 (1=发声, 0=静音)
 */
void hal_buzzer_set(uint8_t on);

/**
 * @brief 5ms 固定周期中断内调用的按键消抖与短/长按状态机扫描
 */
void hal_key_scan_5ms(void);

/**
 * @brief 消费指定按键的“短按释放事件”（读取后自动清零事件标志，避免重复触发）
 */
uint8_t hal_key_take_short(key_id_t key);

/**
 * @brief 消费指定按键的“长按到达事件”（达到 500ms 时触发一次，读取后自动清零）
 */
uint8_t hal_key_take_long(key_id_t key);

/**
 * @brief 查询指定按键当前的物理实时消抖状态
 */
key_state_t hal_key_get_state(key_id_t key);

#endif /* __HAL_GPIO_H__ */
