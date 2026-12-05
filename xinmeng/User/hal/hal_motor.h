/**
 * @file    hal_motor.h
 * @brief   TB6612 三路有刷直流电机驱动接口（底盘左轮 + 底盘右轮 + 倒立摆电机）
 */
#ifndef __HAL_MOTOR_H__
#define __HAL_MOTOR_H__

#include "common_typedef.h"

/**
 * @brief 初始化三路 10kHz PWM 定时器输出、GPIO 及 TB6612 使能脚
 */
void hal_motor_init(void);

/**
 * @brief 同时下发底盘左右轮 PWM 占空比 (逻辑范围: -10000 ~ +10000)
 */
void hal_motor_set_duty(int32_t duty_left, int32_t duty_right);

/**
 * @brief 单独设置底盘左轮 PWM (TIM3_CH1 / PA6)
 */
void hal_motor_set_left(int32_t duty);

/**
 * @brief 单独设置底盘右轮 PWM (TIM1_CH2 / PE11)
 */
void hal_motor_set_right(int32_t duty);

/**
 * @brief 单独设置倒立摆驱动电机 PWM (TIM1_CH3 / PE13)
 */
void hal_motor_set_pendulum(int32_t duty);

/**
 * @brief 立即关闭全部三路电机输出（IN1/IN2 拉低、PWM 置 0）
 */
void hal_motor_stop_all(void);

#endif /* __HAL_MOTOR_H__ */
