#include "hal_encoder.h"
#include "app_config.h"
#include "tim.h"

void hal_encoder_init(void)
{
    HAL_TIM_Encoder_Start(&ENCODER_L_TIM_HANDLE, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&ENCODER_R_TIM_HANDLE, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&ENCODER_P_TIM_HANDLE, TIM_CHANNEL_ALL);
    hal_encoder_clear_all();
}

int16_t hal_encoder_get_left_delta(void)
{
    int16_t cnt = (int16_t)__HAL_TIM_GET_COUNTER(&ENCODER_L_TIM_HANDLE);
    __HAL_TIM_SET_COUNTER(&ENCODER_L_TIM_HANDLE, 0U);
    return (int16_t)(cnt * ENCODER_LEFT_SIGN);
}

int16_t hal_encoder_get_right_delta(void)
{
    int16_t cnt = (int16_t)__HAL_TIM_GET_COUNTER(&ENCODER_R_TIM_HANDLE);
    __HAL_TIM_SET_COUNTER(&ENCODER_R_TIM_HANDLE, 0U);
    return (int16_t)(cnt * ENCODER_RIGHT_SIGN);
}

int16_t hal_encoder_get_pendulum_delta(void)
{
    int16_t cnt = (int16_t)__HAL_TIM_GET_COUNTER(&ENCODER_P_TIM_HANDLE);
    __HAL_TIM_SET_COUNTER(&ENCODER_P_TIM_HANDLE, 0U);
    return (int16_t)(cnt * ENCODER_PEND_SIGN);
}

void hal_encoder_clear_all(void)
{
    __HAL_TIM_SET_COUNTER(&ENCODER_L_TIM_HANDLE, 0U);
    __HAL_TIM_SET_COUNTER(&ENCODER_R_TIM_HANDLE, 0U);
    __HAL_TIM_SET_COUNTER(&ENCODER_P_TIM_HANDLE, 0U);
}
