#include "mw_interrupt.h"
#include "app_config.h"
#include "app_system.h"
#include "hal_gpio.h"
#include "hal_track.h"
#include "mw_attitude.h"
#include "mw_pendulum_ctrl.h"

static TIM_HandleTypeDef s_htim6;

void mw_interrupt_init(void)
{
    __HAL_RCC_TIM6_CLK_ENABLE();

    /* APB1 定时器时钟 72MHz: 72MHz / (7199+1) = 10kHz; 50 ticks = 5.0ms */
    s_htim6.Instance = TIM6;
    s_htim6.Init.Prescaler = 7199U;
    s_htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
    s_htim6.Init.Period = (CTRL_PERIOD_MS * 10U) - 1U;
    s_htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_Base_Init(&s_htim6) != HAL_OK)
    {
        Error_Handler();
    }

    HAL_NVIC_SetPriority(TIM6_IRQn, 2U, 0U);
    HAL_NVIC_EnableIRQ(TIM6_IRQn);

    HAL_TIM_Base_Start_IT(&s_htim6);
}

void TIM6_IRQHandler(void)
{
    if (__HAL_TIM_GET_FLAG(&s_htim6, TIM_FLAG_UPDATE) != RESET &&
        __HAL_TIM_GET_IT_SOURCE(&s_htim6, TIM_IT_UPDATE) != RESET)
    {
        __HAL_TIM_CLEAR_IT(&s_htim6, TIM_IT_UPDATE);
        PIT_5ms_Callback();
    }
}

void PIT_5ms_Callback(void)
{
    static uint16_t s_sensor_retry_cnt = 0U;
    g_sys_status.ctrl_isr_cnt++;

    /* 1. 按键消抖扫描 */
    hal_key_scan_5ms();

    /* 2. 固定 5ms 读取 WDD35D4 角度传感器并差分滤波更新摆杆倾角与角速度 */
    if (!g_sys_status.sensor_fault || (++s_sensor_retry_cnt >= 100U))
    {
        s_sensor_retry_cnt = 0U;
        if (mw_attitude_update_5ms(&g_attitude, &g_ctrl_params) != 0)
        {
            g_sys_status.sensor_fault = 1U;
            if (g_sys_status.state == SYS_STATE_RUNNING)
            {
                g_sys_status.state = SYS_STATE_ERROR;
            }
        }
        else
        {
            g_sys_status.sensor_fault = 0U;
        }
    }

    /* 3. 读取 8 路数字循迹传感器 */
    hal_track_update(&g_track);

    /* 4. 倒立摆平衡 + 速度 + 循迹控制律与安全保护 */
    mw_pendulum_ctrl_step_5ms(&g_sys_status, &g_ctrl_params, &g_attitude, &g_track, &g_ctrl_state);
}
