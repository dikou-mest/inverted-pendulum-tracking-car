/**
 * @file    hal_encoder.h
 * @brief   三路正交霍尔编码器 HAL 驱动接口 (TIM2 左轮 / TIM4 右轮 / TIM8 倒立摆电机)
 */
#ifndef __HAL_ENCODER_H__
#define __HAL_ENCODER_H__

#include "common_typedef.h"

/**
 * @brief 开启 TIM2 / TIM4 / TIM8 硬件正交编码器计数并清零计数器
 */
void hal_encoder_init(void);

/**
 * @brief 读取左轮 (TIM2) 自上次读取以来的有符号脉冲增量，并清零计数器
 */
int16_t hal_encoder_get_left_delta(void);

/**
 * @brief 读取右轮 (TIM4) 自上次读取以来的有符号脉冲增量，并清零计数器
 */
int16_t hal_encoder_get_right_delta(void);

/**
 * @brief 读取倒立摆电机 (TIM8) 自上次读取以来的有符号脉冲增量，并清零计数器
 */
int16_t hal_encoder_get_pendulum_delta(void);

/**
 * @brief 清零三路编码器硬件计数器
 */
void hal_encoder_clear_all(void);

#endif /* __HAL_ENCODER_H__ */
