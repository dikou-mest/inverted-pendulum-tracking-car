/**
 * @file    app_system.c
 * @brief   应用层总控逻辑：参数管理、人机交互（按键/OLED/蜂鸣器/LED）、蓝牙命令调度
 * @note    系统前后台职责划分：
 *          - 前台 (TIM6 5ms 中断): 按键采样、ADC 角度读取与滤波、8路循迹读取、倒立摆与底盘闭环控制；
 *          - 后台 (main while 循环调用 system_update): 非阻塞声光状态指示、按键事件消费、串口收发与 OLED 刷新。
 */
#include "app_system.h"
#include "app_config.h"
#include "hal_angle.h"
#include "hal_encoder.h"
#include "hal_flash.h"
#include "hal_gpio.h"
#include "hal_motor.h"
#include "hal_oled.h"
#include "hal_track.h"
#include "hal_uart.h"
#include "hal_camera.h"
#include "mw_attitude.h"
#include "mw_interrupt.h"
#include "mw_pendulum_ctrl.h"
#include "mw_detour.h"
#include <math.h>
#include <string.h>

system_status_t g_sys_status = { 0 };       /* 全局系统状态（主循环与 5ms 中断共用） */
ctrl_params_t g_ctrl_params = { 0 };        /* 全局可调控制参数（支持 Flash 掉电存取） */
attitude_state_t g_attitude = { 0 };        /* 全局 WDD35D4 角度/角速度采样状态 */
track_state_t g_track = { 0 };              /* 全局 8 路循迹传感器状态 */
pendulum_ctrl_state_t g_ctrl_state = { 0 }; /* 全局闭环控制观测量与输出 PWM 状态 */

static sys_state_t s_last_observed_state = SYS_STATE_INIT; /* 上一次主循环观测到的状态，用于边沿蜂鸣提示 */

/**
 * @brief 恢复所有控制参数为 app_config.h 中的出厂默认值
 */
static void load_default_params(ctrl_params_t *p)
{
    p->upright_kp = DEFAULT_UPRIGHT_KP;
    p->upright_ki = DEFAULT_UPRIGHT_KI;
    p->upright_kd = DEFAULT_UPRIGHT_KD;
    p->arm_pos_kp = DEFAULT_ARM_POS_KP;
    p->arm_pos_zero_k = DEFAULT_ARM_POS_ZERO_K;
    p->velocity_kp = DEFAULT_VELOCITY_KP;
    p->velocity_ki = DEFAULT_VELOCITY_KI;
    p->turn_kp = DEFAULT_TURN_KP;
    p->turn_kd = DEFAULT_TURN_KD;
    p->zero_angle_deg = DEFAULT_ZERO_ANGLE_DEG;
    p->base_speed_mm_s = DEFAULT_BASE_SPEED_MM_S;
    p->lap_distance_mm = DEFAULT_LAP_DISTANCE_MM;
}

/**
 * @brief 触发指定时长的非阻塞蜂鸣器响铃（由主循环定时自动关闭）
 */
static void trigger_beep_ms(uint32_t duration_ms)
{
    uint32_t now = HAL_GetTick(); /* 当前系统毫秒时间戳 */
    g_sys_status.buzzer_until_ms = now + duration_ms;
    hal_buzzer_set(1U);
}

/**
 * @brief 在 OLED 调参页调整当前光标选中的控制参数或运行模式
 * @param dir    增减方向：>=0 为增大，<0 为减小
 * @param coarse 步长模式：1=粗调（×5 步长），0=微调（×1 步长）
 */
static void adjust_selected_param(int8_t dir, uint8_t coarse)
{
    float mul = coarse ? 5.0f : 1.0f;         /* 粗调倍率：5x 或 1x */
    float sign = (dir >= 0) ? 1.0f : -1.0f;   /* 调整方向符号 */
    float factor = sign * mul;                /* 综合步长倍率 */

    switch (g_sys_status.param_select_idx)
    {
    case 0U:
        g_ctrl_params.upright_kp += 5.0f * factor;
        break;
    case 1U:
        g_ctrl_params.upright_ki += 0.1f * factor;
        break;
    case 2U:
        g_ctrl_params.upright_kd += 0.5f * factor;
        break;
    case 3U:
        g_ctrl_params.arm_pos_kp += 0.05f * factor;
        if (g_ctrl_params.arm_pos_kp < 0.0f)
        {
            g_ctrl_params.arm_pos_kp = 0.0f; /* 位置回中增益最低限制为 0 */
        }
        break;
    case 4U:
        g_ctrl_params.velocity_kp += 0.10f * factor;
        break;
    case 5U:
        g_ctrl_params.velocity_ki += 0.02f * factor;
        break;
    case 6U:
        g_ctrl_params.turn_kp += 5.0f * factor;
        break;
    case 7U:
        g_ctrl_params.turn_kd += 1.0f * factor;
        break;
    case 8U:
        g_ctrl_params.zero_angle_deg += 0.20f * factor;
        break;
    case 9U:
        g_ctrl_params.base_speed_mm_s += 10.0f * factor;
        break;
    case 10U:
        g_ctrl_params.lap_distance_mm += 50.0f * factor;
        if (g_ctrl_params.lap_distance_mm < 500.0f)
        {
            g_ctrl_params.lap_distance_mm = 500.0f;
        }
        break;
    case 11U:
        /* 索引 11 对应运行模式开关：在循迹与纯平衡之间切换 */
        g_sys_status.run_mode = (g_sys_status.run_mode == RUN_MODE_TRACK)
                                    ? RUN_MODE_BALANCE
                                    : RUN_MODE_TRACK;
        trigger_beep_ms(PROMPT_BEEP_SHORT_MS);
        return;
    case 12U:
        g_ctrl_params.arm_pos_zero_k += 0.0001f * factor;
        if (g_ctrl_params.arm_pos_zero_k < 0.0f)
        {
            g_ctrl_params.arm_pos_zero_k = 0.0f;
        }
        else if (g_ctrl_params.arm_pos_zero_k > PENDULUM_POS_ZERO_K_MAX)
        {
            g_ctrl_params.arm_pos_zero_k = PENDULUM_POS_ZERO_K_MAX;
        }
        break;
    default:
        break;
    }
    g_sys_status.flash_saved_flag = 0U; /* 参数被修改后清除“已保存”星号标记 */
}

/**
 * @brief 尝试启动平衡/循迹控制
 * @note  仅当传感器正常、未进入电位器电气死区且摆杆已手动扶正到 ±38° 内时才允许发车
 */
uint8_t system_request_start(void)
{
    if (g_sys_status.sensor_fault || g_attitude.in_deadzone)
    {
        trigger_beep_ms(PROMPT_BEEP_SHORT_MS);
        return 0U;
    }
    if (fabsf(g_attitude.pendulum_angle_deg) >= PENDULUM_FALL_ANGLE_DEG)
    {
        /* 摆杆未扶正时拒绝发车并短鸣提示，防止一上电电机猛抽 */
        trigger_beep_ms(PROMPT_BEEP_SHORT_MS);
        return 0U;
    }
    uint8_t dummy = 0U;
    (void)hal_camera_take_digits(&dummy, &dummy, &dummy, &dummy); /* 丢弃发车前残留未读数字帧 */
    mw_pendulum_ctrl_reset(&g_ctrl_state);
    g_sys_status.state = SYS_STATE_RUNNING;
    trigger_beep_ms(PROMPT_START_MS);
    return 1U;
}

/**
 * @brief 紧急停机（关闭电机逻辑在下一个 5ms 中断生效，同时记录 STOP 状态）
 */
void system_request_stop(void)
{
    g_sys_status.state = SYS_STATE_STOP;
    trigger_beep_ms(PROMPT_STOP_MS);
}

/**
 * @brief 消费所有按键短按/长按事件并分发到菜单/校准/起停动作
 */
static void handle_keys(void)
{
    /* KEY1 短按：运行中则急停，否则校验安全条件后发车 */
    if (hal_key_take_short(KEY_1))
    {
        if (g_sys_status.state == SYS_STATE_RUNNING)
        {
            system_request_stop();
        }
        else
        {
            system_request_start();
        }
    }

    /* KEY2 短按：循环切换 OLED 界面 (HOME -> PARAMS -> SENSOR) */
    if (hal_key_take_short(KEY_2))
    {
        g_sys_status.screen_mode = (screen_mode_t)((g_sys_status.screen_mode + 1U) % 3U);
        hal_oled_clear();
    }

    /* KEY2 长按：在调参页内循环选中下一个参数项 (共 13 项) */
    if (hal_key_take_long(KEY_2))
    {
        if (g_sys_status.screen_mode == SCREEN_MODE_PARAMS)
        {
            g_sys_status.param_select_idx = (uint8_t)((g_sys_status.param_select_idx + 1U) % 13U);
        }
    }

    /* KEY3 短按：调参页为参数微调(+)，非调参页为一键标定竖直零点并清空里程 */
    if (hal_key_take_short(KEY_3))
    {
        if (g_sys_status.screen_mode == SCREEN_MODE_PARAMS)
        {
            adjust_selected_param(1, 0U);
        }
        else
        {
            g_ctrl_params.zero_angle_deg = mw_attitude_get_raw_pendulum_deg(&g_attitude);
            g_ctrl_state.odom_distance_mm = 0.0f;
            g_ctrl_state.corner_count = 0U;
            g_ctrl_state.run_time_ms = 0U;
            g_sys_status.flash_saved_flag = 0U;
            trigger_beep_ms(PROMPT_BEEP_SHORT_MS);
        }
    }

    /* KEY3 长按：调参页为参数粗调(+5倍)，非调参页为切换 循迹/纯平衡 模式 */
    if (hal_key_take_long(KEY_3))
    {
        if (g_sys_status.screen_mode == SCREEN_MODE_PARAMS)
        {
            adjust_selected_param(1, 1U);
        }
        else
        {
            g_sys_status.run_mode = (g_sys_status.run_mode == RUN_MODE_TRACK)
                                        ? RUN_MODE_BALANCE
                                        : RUN_MODE_TRACK;
            trigger_beep_ms(PROMPT_BEEP_SHORT_MS);
        }
    }

    /* KEY4 短按：调参页为参数微调(-)，非调参页为从 Flash 重载历史参数 */
    if (hal_key_take_short(KEY_4))
    {
        if (g_sys_status.screen_mode == SCREEN_MODE_PARAMS)
        {
            adjust_selected_param(-1, 0U);
        }
        else
        {
            if (!hal_flash_load_params(&g_ctrl_params))
            {
                load_default_params(&g_ctrl_params);
                g_sys_status.flash_loaded = 0U;
            }
            else
            {
                g_sys_status.flash_loaded = 1U;
            }
            trigger_beep_ms(PROMPT_BEEP_SHORT_MS);
        }
    }

    /* KEY4 长按：任意页面均可将当前所有参数写入 Flash 末页持久化 */
    if (hal_key_take_long(KEY_4))
    {
        g_sys_status.flash_saved_flag = hal_flash_save_params(&g_ctrl_params);
        if (g_sys_status.flash_saved_flag)
        {
            g_sys_status.flash_loaded = 1U;
            trigger_beep_ms(PROMPT_START_MS);
        }
        else
        {
            trigger_beep_ms(PROMPT_BEEP_SHORT_MS);
        }
    }
}

/**
 * @brief 根据系统状态变化与运行模式更新蜂鸣器响铃与板载 LED 闪烁节奏
 */
static void update_audio_visual_prompts(void)
{
    uint32_t now = g_sys_status.tick_ms; /* 本拍主循环时间戳 */

    /* 状态边沿变化提示音 */
    if (g_sys_status.state != s_last_observed_state)
    {
        if (g_sys_status.state == SYS_STATE_RUNNING)
        {
            trigger_beep_ms(PROMPT_START_MS);
        }
        else if (g_sys_status.state == SYS_STATE_FINISHED ||
                 g_sys_status.state == SYS_STATE_FALLEN ||
                 g_sys_status.state == SYS_STATE_ERROR)
        {
            trigger_beep_ms(PROMPT_STOP_MS);
        }
        s_last_observed_state = g_sys_status.state;
    }

    /* 蜂鸣器非阻塞到时关闭 */
    if ((int32_t)(g_sys_status.buzzer_until_ms - now) > 0)
    {
        hal_buzzer_set(1U);
    }
    else
    {
        hal_buzzer_set(0U);
    }

    /* LED 节奏：运行中常亮，异常/倾倒/完赛快闪(200ms)，待机慢闪(1000ms) */
    switch (g_sys_status.state)
    {
    case SYS_STATE_RUNNING:
        hal_led_set(1U);
        break;
    case SYS_STATE_FINISHED:
    case SYS_STATE_FALLEN:
    case SYS_STATE_ERROR:
        if ((now - g_sys_status.led_blink_tick_ms) >= 200U)
        {
            g_sys_status.led_blink_tick_ms = now;
            hal_led_toggle();
        }
        break;
    default:
        if ((now - g_sys_status.led_blink_tick_ms) >= 1000U)
        {
            g_sys_status.led_blink_tick_ms = now;
            hal_led_toggle();
        }
        break;
    }
}

/**
 * @brief 系统总初始化入口（由 main() 在 CubeMX 外设初始化完成后调用）
 */
void system_init(void)
{
    memset(&g_sys_status, 0, sizeof(g_sys_status));
    g_sys_status.state = SYS_STATE_INIT;
    g_sys_status.screen_mode = SCREEN_MODE_HOME;
    s_last_observed_state = SYS_STATE_INIT;

    /* 提升 SysTick 优先级高于 TIM6(2)，确保 TIM6 内 HAL_GetTick/ADC 超时计时正常工作 */
    HAL_NVIC_SetPriority(SysTick_IRQn, 0U, 0U);

    load_default_params(&g_ctrl_params);
    g_sys_status.flash_loaded = hal_flash_load_params(&g_ctrl_params);

    hal_gpio_init();
    hal_motor_init();
    hal_encoder_init();
    hal_oled_init();
    hal_uart_init();
    hal_camera_init(); /* USART1 视觉数字帧中断接收 (AA d1 d2 d3 55) */

    mw_attitude_init(&g_attitude);
    mw_pendulum_ctrl_init(&g_ctrl_state);

    hal_oled_show_line(0U, "XM19 InvertedCar");
    hal_oled_show_line(2U, "Init WDD35D4...");

    if (hal_angle_init() == 0)
    {
        hal_oled_show_line(3U, "Check PA4 ADC1...");
        if (mw_attitude_calibrate(&g_attitude) == 0 &&
            mw_attitude_update_5ms(&g_attitude, &g_ctrl_params) == 0)
        {
            g_sys_status.sensor_fault = 0U;
            g_sys_status.state = SYS_STATE_READY;
        }
        else
        {
            g_sys_status.sensor_fault = 1U;
            g_sys_status.state = SYS_STATE_ERROR;
        }
    }
    else
    {
        g_sys_status.sensor_fault = 1U;
        g_sys_status.state = SYS_STATE_ERROR;
    }

    hal_oled_clear();
    trigger_beep_ms(g_sys_status.sensor_fault ? PROMPT_STOP_MS : PROMPT_START_MS);
    s_last_observed_state = g_sys_status.state;

    /* 最后再使能 TIM6 5ms 周期中断，保证所有底层与全局状态已就绪 */
    mw_interrupt_init();
}

/**
 * @brief 消费视觉数字识别模块的新帧：更新 OLED 显示数据并在循迹纸前停车态触发对应模 3 动作
 */
static void handle_camera_digits(void)
{
    uint8_t d1 = 0U;   /* 百位 */
    uint8_t d2 = 0U;   /* 十位 */
    uint8_t d3 = 0U;   /* 个位 */
    uint8_t mod3 = 0U; /* 模3结果 */

    if (hal_camera_take_digits(&d1, &d2, &d3, &mod3))
    {
        g_sys_status.digit_d1 = d1;
        g_sys_status.digit_d2 = d2;
        g_sys_status.digit_d3 = d3;
        g_sys_status.digit_mod3 = mod3;
        g_sys_status.digit_valid = 1U;

        /* 仅循迹运行态接受绕行触发；其它状态只更新显示不动作 */
        if (g_sys_status.state == SYS_STATE_RUNNING && g_sys_status.run_mode == RUN_MODE_TRACK)
        {
            mw_detour_trigger(mod3);
        }
    }
}

/**
 * @brief 主循环非实时任务更新入口
 */
void system_update(void)
{
    static uint32_t s_last_oled_ms = 0U; /* 上一次刷新 OLED 的时间戳 */

    g_sys_status.tick_ms = HAL_GetTick();

    handle_keys();
    handle_camera_digits();
    update_audio_visual_prompts();
    hal_uart_poll_commands(&g_ctrl_params, &g_attitude, &g_ctrl_state, &g_track, &g_sys_status);

    /* 按 100ms 固定间隔刷新 OLED，避免软件 I2C 占满 CPU 或频繁阻塞蓝牙收发 */
    if ((g_sys_status.tick_ms - s_last_oled_ms) >= OLED_REFRESH_MS)
    {
        s_last_oled_ms = g_sys_status.tick_ms;
        switch (g_sys_status.screen_mode)
        {
        case SCREEN_MODE_HOME:
            hal_display_home(&g_sys_status, &g_attitude, &g_ctrl_state, &g_track, &g_ctrl_params);
            break;
        case SCREEN_MODE_PARAMS:
            hal_display_params(&g_sys_status, &g_ctrl_params);
            break;
        case SCREEN_MODE_SENSOR:
            hal_display_sensor(&g_attitude, &g_ctrl_state, &g_track);
            break;
        default:
            break;
        }
    }
}
