/**
 * @file    hal_encoder.c
 * @brief   三路定时器正交编码器脉冲增量采集驱动实现
 * @note    采用“读取 CNT 后立刻清零”的方式获取 5ms 周期速度增量：
 *          将寄存器无符号值强转为 int16_t 可自动将反向计数溢出 (65535, 65534...) 解释为负数 (-1, -2...)。
 */
#include "hal_encoder.h"
#include "app_config.h"
#include "tim.h"

/**
 * @brief 启动三路定时器硬件编码器模式并初始化归零
 */
void hal_encoder_init(void)
{
    HAL_TIM_Encoder_Start(&ENCODER_L_TIM_HANDLE, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&ENCODER_R_TIM_HANDLE, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&ENCODER_P_TIM_HANDLE, TIM_CHANNEL_ALL);
    hal_encoder_clear_all();
}

/**
 * @brief 读取并清零左轮编码器 (TIM2) 脉冲增量，乘以方向极性 ENCODER_LEFT_SIGN
 */
int16_t hal_encoder_get_left_delta(void)
{
    int16_t cnt = (int16_t)__HAL_TIM_GET_COUNTER(&ENCODER_L_TIM_HANDLE); /* 左轮原始有符号计数差 */
    __HAL_TIM_SET_COUNTER(&ENCODER_L_TIM_HANDLE, 0U);
    return (int16_t)(cnt * ENCODER_LEFT_SIGN);
}

/**
 * @brief 读取并清零右轮编码器 (TIM4) 脉冲增量，乘以方向极性 ENCODER_RIGHT_SIGN
 */
int16_t hal_encoder_get_right_delta(void)
{
    int16_t cnt = (int16_t)__HAL_TIM_GET_COUNTER(&ENCODER_R_TIM_HANDLE); /* 右轮原始有符号计数差 */
    __HAL_TIM_SET_COUNTER(&ENCODER_R_TIM_HANDLE, 0U);
    return (int16_t)(cnt * ENCODER_RIGHT_SIGN);
}

/**
 * @brief 读取并清零倒立摆电机编码器 (TIM8) 脉冲增量，乘以方向极性 ENCODER_PEND_SIGN
 */
int16_t hal_encoder_get_pendulum_delta(void)
{
    int16_t cnt = (int16_t)__HAL_TIM_GET_COUNTER(&ENCODER_P_TIM_HANDLE); /* 倒立摆电机原始计数差 */
    __HAL_TIM_SET_COUNTER(&ENCODER_P_TIM_HANDLE, 0U);
    return (int16_t)(cnt * ENCODER_PEND_SIGN);
}

/**
 * @brief 一键清零全部三路编码器硬件计数值
 */
void hal_encoder_clear_all(void)
{
    __HAL_TIM_SET_COUNTER(&ENCODER_L_TIM_HANDLE, 0U);
    __HAL_TIM_SET_COUNTER(&ENCODER_R_TIM_HANDLE, 0U);
    __HAL_TIM_SET_COUNTER(&ENCODER_P_TIM_HANDLE, 0U);
}
