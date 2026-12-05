#include "app_system.h"
#include "app_config.h"
#include "hal_encoder.h"
#include "hal_flash.h"
#include "hal_gpio.h"
#include "hal_motor.h"
#include "hal_angle.h"
#include "hal_oled.h"
#include "hal_track.h"
#include "hal_uart.h"
#include "mw_attitude.h"
#include "mw_interrupt.h"
#include "mw_pendulum_ctrl.h"
#include <math.h>
#include <string.h>

system_status_t g_sys_status = { 0 };
ctrl_params_t g_ctrl_params = { 0 };
attitude_state_t g_attitude = { 0 };
track_state_t g_track = { 0 };
pendulum_ctrl_state_t g_ctrl_state = { 0 };

static sys_state_t s_last_observed_state = SYS_STATE_INIT;

static void load_default_params(ctrl_params_t *p)
{
    p->upright_kp = DEFAULT_UPRIGHT_KP;
    p->upright_ki = DEFAULT_UPRIGHT_KI;
    p->upright_kd = DEFAULT_UPRIGHT_KD;
    p->arm_pos_kp = DEFAULT_ARM_POS_KP;
    p->velocity_kp = DEFAULT_VELOCITY_KP;
    p->velocity_ki = DEFAULT_VELOCITY_KI;
    p->turn_kp = DEFAULT_TURN_KP;
    p->turn_kd = DEFAULT_TURN_KD;
    p->zero_angle_deg = DEFAULT_ZERO_ANGLE_DEG;
    p->base_speed_mm_s = DEFAULT_BASE_SPEED_MM_S;
    p->lap_distance_mm = DEFAULT_LAP_DISTANCE_MM;
}

static void trigger_beep_ms(uint32_t duration_ms)
{
    uint32_t now = HAL_GetTick();
    g_sys_status.buzzer_until_ms = now + duration_ms;
    hal_buzzer_set(1U);
}

static void adjust_selected_param(int8_t dir, uint8_t coarse)
{
    float mul = coarse ? 5.0f : 1.0f;
    float sign = (dir >= 0) ? 1.0f : -1.0f;
    float factor = sign * mul;

    switch (g_sys_status.param_select_idx)
    {
    case 0U:
        g_ctrl_params.upright_kp += 5.0f * factor;
        break;
    case 1U:
        g_ctrl_params.upright_ki += 0.5f * factor;
        break;
    case 2U:
        g_ctrl_params.upright_kd += 0.5f * factor;
        break;
    case 3U:
        g_ctrl_params.arm_pos_kp += 0.05f * factor;
        if (g_ctrl_params.arm_pos_kp < 0.0f)
        {
            g_ctrl_params.arm_pos_kp = 0.0f;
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
        g_sys_status.run_mode = (g_sys_status.run_mode == RUN_MODE_TRACK)
                                    ? RUN_MODE_BALANCE
                                    : RUN_MODE_TRACK;
        trigger_beep_ms(PROMPT_BEEP_SHORT_MS);
        return;
    default:
        break;
    }
    g_sys_status.flash_saved_flag = 0U;
}

uint8_t system_request_start(void)
{
    if (g_sys_status.sensor_fault || g_attitude.in_deadzone)
    {
        trigger_beep_ms(PROMPT_BEEP_SHORT_MS);
        return 0U;
    }
    if (fabsf(g_attitude.pendulum_angle_deg) >= PENDULUM_FALL_ANGLE_DEG)
    {
        /* 摆杆未扶正时拒绝发车并短鸣提示 */
        trigger_beep_ms(PROMPT_BEEP_SHORT_MS);
        return 0U;
    }
    mw_pendulum_ctrl_reset(&g_ctrl_state);
    g_sys_status.state = SYS_STATE_RUNNING;
    trigger_beep_ms(PROMPT_START_MS);
    return 1U;
}

void system_request_stop(void)
{
    g_sys_status.state = SYS_STATE_STOP;
    trigger_beep_ms(PROMPT_STOP_MS);
}

static void handle_keys(void)
{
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

    if (hal_key_take_short(KEY_2))
    {
        g_sys_status.screen_mode = (screen_mode_t)((g_sys_status.screen_mode + 1U) % 3U);
        hal_oled_clear();
    }

    if (hal_key_take_long(KEY_2))
    {
        if (g_sys_status.screen_mode == SCREEN_MODE_PARAMS)
        {
            g_sys_status.param_select_idx = (uint8_t)((g_sys_status.param_select_idx + 1U) % 12U);
        }
    }

    if (hal_key_take_short(KEY_3))
    {
        if (g_sys_status.screen_mode == SCREEN_MODE_PARAMS)
        {
            adjust_selected_param(1, 0U);
        }
        else
        {
            /* 一键标定当前位置为机械直立零点，并清空里程 */
            g_ctrl_params.zero_angle_deg = mw_attitude_get_raw_pendulum_deg(&g_attitude);
            g_ctrl_state.odom_distance_mm = 0.0f;
            g_ctrl_state.corner_count = 0U;
            g_ctrl_state.run_time_ms = 0U;
            g_sys_status.flash_saved_flag = 0U;
            trigger_beep_ms(PROMPT_BEEP_SHORT_MS);
        }
    }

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

static void update_audio_visual_prompts(void)
{
    uint32_t now = g_sys_status.tick_ms;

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

    if ((int32_t)(g_sys_status.buzzer_until_ms - now) > 0)
    {
        hal_buzzer_set(1U);
    }
    else
    {
        hal_buzzer_set(0U);
    }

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

void system_init(void)
{
    memset(&g_sys_status, 0, sizeof(g_sys_status));
    g_sys_status.state = SYS_STATE_INIT;
    g_sys_status.screen_mode = SCREEN_MODE_HOME;
    s_last_observed_state = SYS_STATE_INIT;

    /* 提升 SysTick 优先级高于 TIM6(2)，确保 TIM6 内 ADC 超时计时正常工作 */
    HAL_NVIC_SetPriority(SysTick_IRQn, 0U, 0U);

    load_default_params(&g_ctrl_params);
    g_sys_status.flash_loaded = hal_flash_load_params(&g_ctrl_params);

    hal_gpio_init();
    hal_motor_init();
    hal_encoder_init();
    hal_track_init();
    hal_oled_init();
    hal_uart_init();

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

    /* 启动 5ms 固定周期控制中断 (TIM6) */
    mw_interrupt_init();
}

void system_update(void)
{
    static uint32_t s_last_oled_ms = 0U;

    g_sys_status.tick_ms = HAL_GetTick();

    handle_keys();
    update_audio_visual_prompts();
    hal_uart_poll_commands(&g_ctrl_params, &g_attitude, &g_ctrl_state, &g_track, &g_sys_status);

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
