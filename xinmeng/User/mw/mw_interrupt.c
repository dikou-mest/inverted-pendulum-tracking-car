/**
 * @file    mw_interrupt.c
 * @brief   TIM6 硬件定时中断配置与 5ms (200Hz) 实时控制主节拍调度
 * @note    所有硬实时闭环控制都在 TIM6_IRQHandler -> PIT_5ms_Callback 中执行，
 *          确保采样时间间隔 ∆t = 0.005s 严格稳定，不受主循环 OLED 软件 I2C 刷新耗时影响。
 */
#include "mw_interrupt.h"
#include "app_config.h"
#include "app_system.h"
#include "hal_gpio.h"
#include "hal_track.h"
#include "mw_attitude.h"
#include "mw_pendulum_ctrl.h"

static TIM_HandleTypeDef s_htim6;

/**
 * @brief 配置并使能 TIM6 5ms 周期更新中断
 * @note  APB1 定时器倍频后时钟为 72MHz：
 *        预分频 7199 (+1=7200) -> 计数频率 10kHz (0.1ms/tick)；
 *        重装载值 5*10 - 1 = 49 -> 恰好 5.0ms 产生一次更新中断。
 */
void mw_interrupt_init(void)
{
    __HAL_RCC_TIM6_CLK_ENABLE();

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

/**
 * @brief TIM6 中断服务函数（链接启动文件中的 TIM6_IRQHandler 弱符号）
 */
void TIM6_IRQHandler(void)
{
    if (__HAL_TIM_GET_FLAG(&s_htim6, TIM_FLAG_UPDATE) != RESET &&
        __HAL_TIM_GET_IT_SOURCE(&s_htim6, TIM_IT_UPDATE) != RESET)
    {
        __HAL_TIM_CLEAR_IT(&s_htim6, TIM_IT_UPDATE);
        PIT_5ms_Callback();
    }
}

/**
 * @brief 5ms 核心控制流水线
 */
void PIT_5ms_Callback(void)
{
    static uint16_t s_sensor_retry_cnt = 0U;
    g_sys_status.ctrl_isr_cnt++;

    /* 1. 按键硬件消抖与短/长按计时扫描 */
    hal_key_scan_5ms();

    /* 2. 读取 WDD35D4 角度传感器并更新倾角/角速度（故障时降频至每 500ms 重试一次，防止阻塞） */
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

    /* 3. 读取 8 路数字灰度循迹并计算赛道偏差/直角/横线标志 */
    hal_track_update(&g_track);

    /* 4. 执行倒立摆串级平衡闭环、底盘循迹速度闭环及倒地/完赛保护 */
    mw_pendulum_ctrl_step_5ms(&g_sys_status, &g_ctrl_params, &g_attitude, &g_track, &g_ctrl_state);
}
