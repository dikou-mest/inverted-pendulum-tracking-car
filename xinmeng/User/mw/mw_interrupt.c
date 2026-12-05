/**
 * @file    mw_interrupt.c
 * @brief   基于 CubeMX 生成的 htim6/TIM6_IRQHandler 实现 5ms (200Hz) 实时控制调度
 * @note    所有硬实时闭环控制都在 TIM6 更新中断回调 -> PIT_5ms_Callback 中执行，
 *          确保采样时间间隔 ∆t = 0.005s 严格稳定，不受主循环 OLED 软件 I2C 刷新耗时影响。
 */
#include "mw_interrupt.h"
#include "app_config.h"
#include "app_system.h"
#include "hal_gpio.h"
#include "hal_track.h"
#include "mw_attitude.h"
#include "mw_pendulum_ctrl.h"
#include "tim.h"

/**
 * @brief 校准 CubeMX 生成的 htim6 周期为 CTRL_PERIOD_MS (5ms)、调整 NVIC 优先级并启动中断
 * @note  CubeMX MX_TIM6_Init() 默认 Period=65535 (如 Prescaler=719 时约 655ms 才触发一次)，
 *        且 TIM6_IRQn 默认优先级为 0（会与 SysTick 同级导致中断内延时/超时检测受阻），
 *        因此此处根据当前 Prescaler 自动重算 5ms ARR 并设为优先级 2 后再启动计数中断。
 */
void mw_interrupt_init(void)
{
    uint32_t tim_tick_hz = SystemCoreClock / (htim6.Init.Prescaler + 1U); /* TIM6 实际计数时钟频率 (Hz) */
    uint32_t arr = (tim_tick_hz * CTRL_PERIOD_MS) / 1000U;                /* 目标定时周期对应的计数值 */
    if (arr > 0U)
    {
        arr -= 1U;
    }

    __HAL_TIM_SET_AUTORELOAD(&htim6, arr);
    HAL_TIM_GenerateEvent(&htim6, TIM_EVENTSOURCE_UPDATE);
    __HAL_TIM_CLEAR_FLAG(&htim6, TIM_FLAG_UPDATE);

    /* 保持抢占优先级低于 SysTick(0) 与 USART2(0)，防止 5ms 中断内阻断滴答计时或丢串口字节 */
    HAL_NVIC_SetPriority(TIM6_IRQn, 2U, 0U);
    HAL_TIM_Base_Start_IT(&htim6);
}

/**
 * @brief HAL 定时器周期溢出回调（由 Core/Src/stm32f1xx_it.c 中 TIM6_IRQHandler 触发）
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
    {
        PIT_5ms_Callback();
    }
}

/**
 * @brief 5ms 核心控制流水线
 */
void PIT_5ms_Callback(void)
{
    static uint16_t s_sensor_retry_cnt = 0U; /* 传感器异常时的降频重试节拍计数器 */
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
