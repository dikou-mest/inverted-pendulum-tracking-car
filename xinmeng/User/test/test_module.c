/**
 * @file    test_module.c
 * @brief   分模块硬件自检 / 单元测试实现（仿 car_v1.0 debug.c 的 cyt4bb7_test 框架）
 * @note    约定：
 *          - 每个 test_xxx() 每次调用只推进一步，首次调用用 static init_flag 完成模块初始化；
 *          - 日志统一经 test_log() / test_uart_send() -> USART1 (PA9, 115200bps) 输出，不依赖 printf/microlib；
 *          - 5ms 节拍类测试用 HAL_Delay(5) 软件定时模拟（受 SysTick 粒度影响实际略大于 5ms，
 *            仅用于验证功能与接线/极性，精确闭环调参请在正常模式或 TEST_PIT_5MS 下进行）。
 */
#include "test_module.h"
#include "app_config.h"
#include "app_system.h"
#include "hal_angle.h"
#include "hal_encoder.h"
#include "hal_flash.h"
#include "hal_gpio.h"
#include "hal_motor.h"
#include "hal_oled.h"
#include "hal_track.h"
#include "hal_uart.h"
#include "mw_attitude.h"
#include "mw_interrupt.h"
#include "mw_pendulum_ctrl.h"
#include "mw_detour.h"
#include "usart.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/* ================================ 通用日志与参数辅助 ================================ */

/**
 * @brief 经测试调试串口 USART1 (PA9, 115200bps) 发送字符串
 */
static void test_uart_send(const char *str)
{
    if (str == NULL)
    {
        return;
    }
    HAL_UART_Transmit(&huart1, (const uint8_t *)str, (uint16_t)strlen(str), 25U);
}

/**
 * @brief 格式化字符串并经 USART1 (PA9, 115200bps) 输出测试日志
 */
static void test_log(const char *fmt, ...)
{
    char buf[128]; /* 单行日志格式化缓冲 */
    va_list ap;
    uint16_t len;

    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    len = (uint16_t)strlen(buf);
    if (len > 0U)
    {
        test_uart_send(buf); /* 测试日志统一走 USART1 (PA9, 115200) */
    }
}

/**
 * @brief 装载与 app_system.c load_default_params() 一致的出厂默认控制参数
 */
static void test_load_default_params(ctrl_params_t *p)
{
    memset(p, 0, sizeof(*p));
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

/* ================================ 1. USART1 (PA9/PA10) 调试串口测试 ================================ */

/**
 * @brief 测试 USART1：PA9=TX, PA10=RX, 115200 8N1（外接 USB-TTL 或另一块板）
 * @note  每 500ms 经 PA9 发一条心跳；轮询 PA10 的 RXNE 接收字节并原样回显到 PA9，
 *        收到换行后把整行抄送到 USART2 (test_log) 便于双口对照
 */
static void test_uart(void)
{
    static uint8_t init_flag = 0U;
    static uint32_t last_ms = 0U;
    static char rx_line[64]; /* PA10 收到的一行缓冲 */
    static uint8_t rx_len = 0U; /* 已收字符数 */
    const char *banner = "\r\n=== TEST_UART: USART1 PA9(TX)/PA10(RX) 115200 8N1 ===\r\n"; /* PA9 启动横幅 */

    if (!init_flag)
    {
        test_uart_send(banner);
        test_log("connect USB-TTL (RX<-PA9, TX->PA10, GND), echo received bytes\r\n");
        init_flag = 1U;
        last_ms = HAL_GetTick();
    }

    /* 轮询 PA10 接收：逐字节回显到 PA9，整行结束再抄送到 USART2 日志 */
    while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_RXNE) != RESET)
    {
        uint8_t ch = (uint8_t)(huart1.Instance->DR & 0xFFU); /* 读 SR 后读 DR，同时清 RXNE/ORE */
        HAL_UART_Transmit(&huart1, &ch, 1U, 5U);             /* 原样回显到 PA9 */
        if (ch == '\r' || ch == '\n')
        {
            if (rx_len > 0U)
            {
                rx_line[rx_len] = '\0';
                test_log("USART1 RX: %s\r\n", rx_line);
                rx_len = 0U;
            }
        }
        else if (rx_len < (sizeof(rx_line) - 1U))
        {
            rx_line[rx_len++] = (char)ch;
        }
        else
        {
            rx_len = 0U; /* 超长丢行保护 */
        }
    }

    /* 每 500ms 经 PA9 发一条心跳 */
    if ((HAL_GetTick() - last_ms) >= 500U)
    {
        last_ms = HAL_GetTick();
        test_log("USART1(PA9/PA10) TX OK, tick=%lu ms\r\n", (unsigned long)last_ms);
    }
    HAL_Delay(1U);
}

/* ================================ 2. LED 测试 ================================ */

/**
 * @brief PB15 电平每 250ms 翻转一次并打印状态
 */
static void test_led(void)
{
    static uint8_t init_flag = 0U;
    static uint32_t last_ms = 0U;
    static uint8_t on = 0U;

    if (!init_flag)
    {
        hal_gpio_init();
        test_log("\r\n=== TEST_LED: PB15 ===\r\n");
        init_flag = 1U;
        last_ms = HAL_GetTick();
    }

    if ((HAL_GetTick() - last_ms) >= 250U)
    {
        last_ms = HAL_GetTick();
        on = (uint8_t)(on ? 0U : 1U);
        hal_led_set(on);
        test_log("LED %s\r\n", on ? "ON" : "OFF");
    }
    HAL_Delay(1U);
}

/* ================================ 3. 按键测试 ================================ */

/**
 * @brief 每 5ms 扫描一次 4 路按键，打印短按/长按事件
 */
static void test_key(void)
{
    static uint8_t init_flag = 0U;

    if (!init_flag)
    {
        hal_gpio_init();
        test_log("\r\n=== TEST_KEY: KEY1~KEY4 (PC0~PC3) ===\r\n");
        test_log("press keys to see SHORT/LONG events\r\n");
        init_flag = 1U;
    }

    hal_key_scan_5ms();
    for (uint8_t i = 0U; i < (uint8_t)KEY_NUM; i++)
    {
        key_id_t k = (key_id_t)i; /* 当前遍历到的按键编号 */
        if (hal_key_take_short(k))
        {
            test_log("KEY%u SHORT\r\n", (unsigned)(i + 1U));
        }
        if (hal_key_take_long(k))
        {
            test_log("KEY%u LONG\r\n", (unsigned)(i + 1U));
        }
    }
    HAL_Delay(5U);
}

/* ================================ 4. 蜂鸣器测试 ================================ */

/**
 * @brief PA7 低电平触发蜂鸣器每 300ms 切换鸣响/静音
 */
static void test_buzzer(void)
{
    static uint8_t init_flag = 0U;
    static uint32_t last_ms = 0U;
    static uint8_t on = 0U;

    if (!init_flag)
    {
        hal_gpio_init();
        test_log("\r\n=== TEST_BUZZER: PA7 low-active ===\r\n");
        init_flag = 1U;
        last_ms = HAL_GetTick();
    }

    if ((HAL_GetTick() - last_ms) >= 300U)
    {
        last_ms = HAL_GetTick();
        on = (uint8_t)(on ? 0U : 1U);
        hal_buzzer_set(on);
        test_log("BUZZER %s\r\n", on ? "ON" : "OFF");
    }
    HAL_Delay(1U);
}

/* ================================ 5. WDD35D4 ADC 原始采集测试 ================================ */

/**
 * @brief 每 200ms 打印 PA4/ADC1_IN4 12 次去极值均值、电压、机械角与死区标志
 */
static void test_angle_adc(void)
{
    static uint8_t init_flag = 0U;
    static uint32_t last_ms = 0U;

    if (!init_flag)
    {
        uint8_t adc_ok = (hal_angle_init() == 0) ? 1U : 0U; /* ADC 自校准 + 初次采样是否成功 */
        test_log("\r\n=== TEST_ANGLE_ADC: WDD35D4 PA4/ADC1_IN4 ===\r\n");
        test_log("hal_angle_init: %s\r\n", adc_ok ? "OK" : "FAIL");
        init_flag = 1U;
        last_ms = HAL_GetTick();
    }

    if ((HAL_GetTick() - last_ms) >= 200U)
    {
        uint16_t raw = 0U; /* 本轮去极值平均后的 12 位 ADC 值 */
        last_ms = HAL_GetTick();
        if (hal_angle_read_raw_avg(&raw) == 0)
        {
            test_log("%4u ,%.3f ,%+7.2f%s\r\n",
                     (unsigned)raw,
                     hal_angle_adc_to_voltage(raw),
                     hal_angle_adc_to_deg(raw),
                     hal_angle_is_deadzone(raw) ? " DEADZONE!" : "");
        }
        else
        {
            test_log("ADC read FAIL\r\n");
        }
    }
    HAL_Delay(1U);
}

/* ================================ 6. 姿态解算（滤波角度 + 差分角速度）测试 ================================ */

/**
 * @brief 5ms 周期调用 mw_attitude_update_5ms，每 100ms 打印滤波后倾角与角速度
 */
static void test_attitude(void)
{
    static uint8_t init_flag = 0U;
    static uint8_t log_div = 0U;
    static ctrl_params_t params; /* 测试用参数副本（零点偏移取 0） */

    if (!init_flag)
    {
        hal_angle_init();
        mw_attitude_init(&g_attitude);
        test_load_default_params(&params);
        params.zero_angle_deg = 0.0f;
        test_log("\r\n=== TEST_ATTITUDE: mw_attitude 5ms update ===\r\n");
        test_log("calibrate: %s\r\n", (mw_attitude_calibrate(&g_attitude) == 0) ? "OK" : "FAIL");
        init_flag = 1U;
    }

    if (mw_attitude_update_5ms(&g_attitude, &params) != 0)
    {
        test_log("attitude update FAIL\r\n");
    }
    else if (++log_div >= 20U)
    {
        log_div = 0U;
        test_log("Ang=%+7.2f Gyr=%+8.1f dps ADC=%4u DZ=%u\r\n",
                 g_attitude.pendulum_angle_deg,
                 g_attitude.pendulum_gyro_dps,
                 (unsigned)g_attitude.raw_adc,
                 (unsigned)g_attitude.in_deadzone);
    }
    HAL_Delay(5U);
}

/* ================================ 7. 8 路灰度循迹测试 ================================ */

/**
 * @brief 5ms 采样 8 路循迹，每 100ms 打印位图、压线数、偏差、直角/横线/丢线特征
 */
static void test_track(void)
{
    static uint8_t init_flag = 0U;
    static uint32_t last_ms = 0U;

    if (!init_flag)
    {
        test_log("\r\n=== TEST_TRACK: PB5 PB4 PB3 PD7 PD2 PD0 PC11 PA8 ===\r\n");
        init_flag = 1U;
        last_ms = HAL_GetTick();
    }

    hal_track_update(&g_track);

    if ((HAL_GetTick() - last_ms) >= 100U)
    {
        char bits[9]; /* 8 路位图字符串（左->右） */
        last_ms = HAL_GetTick();
        for (uint8_t i = 0U; i < 8U; i++)
        {
            bits[i] = ((g_track.bits >> (7U - i)) & 1U) ? '1' : '0';
        }
        bits[8] = '\0';
        test_log("Trk=%s cnt=%u err=%+.2f corner=%u cross=%u lost=%u\r\n",
                 bits,
                 (unsigned)g_track.active_count,
                 g_track.line_error,
                 (unsigned)g_track.corner_dir,
                 (unsigned)g_track.cross_line,
                 (unsigned)g_track.line_lost);
    }
    HAL_Delay(5U);
}

/* ================================ 8. 三路编码器测试 ================================ */

/**
 * @brief 每 5ms 读清零三路编码器，按 100ms 窗口统计增量并换算左右轮线速度、累计路程与摆杆电机转速/位置，
 *        同时采样右轮 TIM4 两相引脚 PD12/PD13 的实时电平与 100ms 跳变次数用于排查缺相
 */
static void test_encoder(void)
{
    static uint8_t init_flag = 0U;
    static uint8_t div = 0U;
    static int32_t acc_l = 0;   /* 100ms 窗口左轮累计脉冲 */
    static int32_t acc_r = 0;   /* 100ms 窗口右轮累计脉冲 */
    static int32_t acc_p = 0;   /* 100ms 窗口摆杆电机累计脉冲 */
    static int32_t total_l = 0; /* 上电以来左轮总累计脉冲 */
    static int32_t total_r = 0; /* 上电以来右轮总累计脉冲 */
    static int32_t total_p = 0; /* 上电以来摆杆电机总累计脉冲 */
    static uint8_t prev_d12 = 0U;
    static uint8_t prev_d13 = 0U;
    static uint8_t tog_d12 = 0U; /* 100ms 内 PD12 电平翻转次数 */
    static uint8_t tog_d13 = 0U; /* 100ms 内 PD13 电平翻转次数 */

    if (!init_flag)
    {
        hal_encoder_init();
        total_l = 0;
        total_r = 0;
        total_p = 0;
        prev_d12 = (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_12) == GPIO_PIN_SET) ? 1U : 0U;
        prev_d13 = (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_13) == GPIO_PIN_SET) ? 1U : 0U;
        tog_d12 = 0U;
        tog_d13 = 0U;
        test_log("\r\n=== TEST_ENCODER: TIM2(L) TIM4(R:PD12/PD13) TIM8(P) ===\r\n");
        init_flag = 1U;
    }

    int16_t dl = hal_encoder_get_left_delta();
    int16_t dr = hal_encoder_get_right_delta();
    int16_t dp = hal_encoder_get_pendulum_delta();
    acc_l += dl;
    acc_r += dr;
    acc_p += dp;
    total_l += dl;
    total_r += dr;
    total_p += dp;

    uint8_t cur_d12 = (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_12) == GPIO_PIN_SET) ? 1U : 0U;
    uint8_t cur_d13 = (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_13) == GPIO_PIN_SET) ? 1U : 0U;
    if (cur_d12 != prev_d12)
    {
        tog_d12++;
        prev_d12 = cur_d12;
    }
    if (cur_d13 != prev_d13)
    {
        tog_d13++;
        prev_d13 = cur_d13;
    }

    if (++div >= 20U)
    {
        const float window_s = 0.1f; /* 统计窗口 20 * 5ms = 100ms */
        const float mm_per_cnt = (float)(M_PI * WHEEL_DIAMETER_MM) / ENCODER_COUNTS_PER_REV; /* 单脉冲对应轮面位移 mm */
        float dist_l = (float)total_l * mm_per_cnt;
        float dist_r = (float)total_r * mm_per_cnt;
        float dist_avg = 0.5f * (dist_l + dist_r);
        div = 0U;
        test_log("L:%+4ld(%+5.0f,%+6.1f) R:%+4ld(%+5.0f,%+6.1f) S:%+6.1f P:%+ld D12:%u(t%u) D13:%u(t%u)\r\n",
                 (long)acc_l, (float)acc_l * mm_per_cnt / window_s, dist_l,
                 (long)acc_r, (float)acc_r * mm_per_cnt / window_s, dist_r,
                 dist_avg,
                 (long)total_p,
                 (unsigned)cur_d12, (unsigned)tog_d12,
                 (unsigned)cur_d13, (unsigned)tog_d13);
        (void)acc_p;
        acc_l = 0;
        acc_r = 0;
        acc_p = 0;
        tog_d12 = 0U;
        tog_d13 = 0U;
    }
    HAL_Delay(5U);
}

/* ================================ 9. 三路电机开环测试 ================================ */

/**
 * @brief 电机测试步骤描述
 */
typedef enum
{
    MOTOR_CH_LEFT = 0, /* 底盘左轮 */
    MOTOR_CH_RIGHT,    /* 底盘右轮 */
    MOTOR_CH_PEND,     /* 倒立摆电机 */
    MOTOR_CH_ALL       /* 全部停机 */
} motor_test_ch_t;

typedef struct
{
    motor_test_ch_t ch; /* 被驱动通道 */
    int32_t duty;       /* 逻辑占空比 -10000~+10000 */
    uint16_t hold_ms;   /* 保持时长 ms */
    const char *desc;   /* 日志描述 */
} motor_test_step_t;

static const motor_test_step_t s_motor_seq[] = {
    { MOTOR_CH_LEFT,  3000, 600U,  "LEFT  +3000 (正转)" },
    { MOTOR_CH_LEFT, -3000, 600U,  "LEFT  -3000 (反转)" },
    { MOTOR_CH_LEFT,     0, 300U,  "LEFT  STOP" },
    { MOTOR_CH_RIGHT, 3000, 600U,  "RIGHT +3000 (正转)" },
    { MOTOR_CH_RIGHT,-3000, 600U,  "RIGHT -3000 (反转)" },
    { MOTOR_CH_RIGHT,    0, 300U,  "RIGHT STOP" },
    { MOTOR_CH_PEND,  3000, 600U,  "PEND  +3000 (正转)" },
    { MOTOR_CH_PEND, -3000, 600U,  "PEND  -3000 (反转)" },
    { MOTOR_CH_PEND,     0, 300U,  "PEND  STOP" },
    { MOTOR_CH_ALL,      0, 1500U, "ALL   STOP" },
};

/**
 * @brief 执行单个电机测试步骤并打印描述
 */
static void motor_test_apply(const motor_test_step_t *step)
{
    switch (step->ch)
    {
    case MOTOR_CH_LEFT:
        hal_motor_set_left(step->duty);
        break;
    case MOTOR_CH_RIGHT:
        hal_motor_set_right(step->duty);
        break;
    case MOTOR_CH_PEND:
        hal_motor_set_pendulum(step->duty);
        break;
    case MOTOR_CH_ALL:
    default:
        hal_motor_stop_all();
        break;
    }
    test_log("MOTOR: %s\r\n", step->desc);
}

/**
 * @brief 按 s_motor_seq 顺序循环驱动左轮/右轮/摆杆电机正反转，用于核查接线与方向极性
 */
static void test_motor(void)
{
    static uint8_t init_flag = 0U;
    static uint8_t step = 0U;
    static uint32_t step_ms = 0U;

    if (!init_flag)
    {
        hal_motor_init();
        test_log("\r\n=== TEST_MOTOR: 请先架空车轮与摆杆 ===\r\n");
        step = 0U;
        motor_test_apply(&s_motor_seq[step]);
        step_ms = HAL_GetTick();
        init_flag = 1U;
    }

    if ((HAL_GetTick() - step_ms) >= s_motor_seq[step].hold_ms)
    {
        step = (uint8_t)((step + 1U) % (sizeof(s_motor_seq) / sizeof(s_motor_seq[0])));
        motor_test_apply(&s_motor_seq[step]);
        step_ms = HAL_GetTick();
    }
    HAL_Delay(1U);
}

/* ================================ 10. OLED 显示测试 ================================ */

/**
 * @brief 初始化 SSD1306 并静态显示字符集样例、动态刷新计数器与运行秒数
 */
static void test_oled(void)
{
    static uint8_t init_flag = 0U;
    static uint32_t last_ms = 0U;
    static uint16_t cnt = 0U;
    char line[24]; /* 单行显示缓存 */

    if (!init_flag)
    {
        hal_oled_init();
        hal_oled_clear();
        hal_oled_show_line(0U, "XM19 OLED TEST");
        hal_oled_show_line(1U, "PB11=SCL PB13=SDA");
        hal_oled_show_line(2U, "0123456789 +-.:");
        hal_oled_show_line(6U, "TEST_OLED RUNNING");
        test_log("\r\n=== TEST_OLED: SSD1306 128x64 ===\r\n");
        init_flag = 1U;
        last_ms = HAL_GetTick();
    }

    if ((HAL_GetTick() - last_ms) >= 200U)
    {
        last_ms = HAL_GetTick();
        cnt++;
        snprintf(line, sizeof(line), "Counter: %05u", (unsigned)cnt);
        hal_oled_show_line(3U, line);
        snprintf(line, sizeof(line), "Uptime : %lus", (unsigned long)(last_ms / 1000U));
        hal_oled_show_line(4U, line);
    }
    HAL_Delay(1U);
}

/* ================================ 11. 片内 Flash 参数存取测试 ================================ */

/**
 * @brief 擦除 Flash 参数页（用于无历史记录时恢复“未保存”初始状态）
 */
static uint8_t test_flash_erase_page(void)
{
    FLASH_EraseInitTypeDef erase = { 0 }; /* 擦除配置 */
    uint32_t page_error = 0U;             /* 擦除出错页地址 */
    HAL_StatusTypeDef st;

    HAL_FLASH_Unlock();
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.PageAddress = FLASH_PARAM_PAGE_ADDR;
    erase.NbPages = 1U;
    st = HAL_FLASHEx_Erase(&erase, &page_error);
    HAL_FLASH_Lock();
    return (st == HAL_OK) ? 1U : 0U;
}

/**
 * @brief 写入特征参数 -> 回读比对 -> 恢复原备份（无旧记录则擦除页面）的一次性测试
 */
static void test_flash(void)
{
    static uint8_t done = 0U;
    static uint8_t pass_all = 0U;
    static uint32_t last_ms = 0U;

    if (!done)
    {
        ctrl_params_t backup;    /* 测试前的原 Flash 参数备份 */
        ctrl_params_t write_p;   /* 待写入的特征测试参数 */
        ctrl_params_t read_p;    /* 回读参数 */
        uint8_t backup_valid;    /* 原 Flash 是否存在有效参数记录 */
        uint8_t save_ok;         /* 写入结果 */
        uint8_t load_ok;         /* 回读加载结果 */
        uint8_t match;           /* 写入与回读是否逐字节一致 */

        test_log("\r\n=== TEST_FLASH: page 0x0807F800 ===\r\n");
        backup_valid = hal_flash_load_params(&backup);
        test_log("old record valid=%u\r\n", (unsigned)backup_valid);

        if (backup_valid)
        {
            write_p = backup;
        }
        else
        {
            test_load_default_params(&write_p);
        }
        /* 写入一组与默认值截然不同的特征参数，便于确认确实读到了 Flash 中的新内容 */
        write_p.upright_kp = 123.5f;
        write_p.upright_ki = 7.25f;
        write_p.upright_kd = 33.75f;
        write_p.arm_pos_kp = 0.35f;
        write_p.arm_pos_zero_k = 0.0012f;
        write_p.velocity_kp = 2.25f;
        write_p.velocity_ki = 0.45f;
        write_p.turn_kp = 66.5f;
        write_p.turn_kd = 11.5f;
        write_p.zero_angle_deg = -3.25f;
        write_p.base_speed_mm_s = 345.0f;
        write_p.lap_distance_mm = 4321.0f;

        save_ok = hal_flash_save_params(&write_p);
        memset(&read_p, 0, sizeof(read_p));
        load_ok = hal_flash_load_params(&read_p);
        match = (memcmp(&write_p, &read_p, sizeof(ctrl_params_t)) == 0) ? 1U : 0U;
        pass_all = (save_ok && load_ok && match) ? 1U : 0U;
        test_log("save=%u load=%u match=%u => %s\r\n",
                 (unsigned)save_ok, (unsigned)load_ok, (unsigned)match,
                 pass_all ? "PASS" : "FAIL");

        /* 还原现场：原本有参数则写回备份，原本无参数则擦除该页使 next load 返回失败 */
        if (backup_valid)
        {
            test_log("restore backup: %s\r\n", hal_flash_save_params(&backup) ? "OK" : "FAIL");
        }
        else
        {
            test_log("erase page: %s\r\n", test_flash_erase_page() ? "OK" : "FAIL");
        }
        done = 1U;
        last_ms = HAL_GetTick();
    }

    if ((HAL_GetTick() - last_ms) >= 3000U)
    {
        last_ms = HAL_GetTick();
        test_log("FLASH TEST %s\r\n", pass_all ? "PASS" : "FAIL");
    }
    HAL_Delay(1U);
}

/* ================================ 12. 倒立摆电机 TIM8 速度内环 PI 测试 ================================ */

/**
 * @brief 以 300 counts/s 为目标对摆杆电机做"测速 -> PI -> PWM"闭环测试（等效 mw_pendulum_ctrl 内环）
 * @note  数据按 FireWater 协议输出（每行 "当前速度,目标速度,PWM输出\n" 三个通道），
 *        同时发往 USART1 (PA9, 115200 8N1) 与 USART2 (PA2, 230400)，可直接接 FireWater 看波形
 */
static void test_pend_speed_pid(void)
{
    static uint8_t init_flag = 0U;
    static uint32_t last_ms = 0U;   /* 上一次采样时刻，用于按真实间隔换算转速 */
    static float speed_lpf = 0.0f;  /* 低通滤波后的 TIM8 转速 counts/s */
    static float err_sum = 0.0f;    /* 速度误差积分累积 */
    const float target_cps = 300.0f; /* 目标转速 counts/s */
    char line[48];                  /* FireWater 波形单行缓冲 */

    if (!init_flag)
    {
        hal_encoder_init();
        hal_motor_init();
        init_flag = 1U;
        last_ms = HAL_GetTick();
    }

    uint32_t now_ms = HAL_GetTick();    /* 本次采样时刻 */
    uint32_t dt_ms = now_ms - last_ms;  /* 两次采样实际间隔 (ms) */
    if (dt_ms == 0U)
    {
        dt_ms = 1U;
    }
    last_ms = now_ms;

    int16_t dp = hal_encoder_get_pendulum_delta();       /* 本周 TIM8 脉冲增量 */
    float raw_vp = (float)dp * 1000.0f / (float)dt_ms;   /* 按实际间隔换算瞬时转速 counts/s */
    speed_lpf = PENDULUM_SPEED_FILTER_ALPHA * raw_vp +
                (1.0f - PENDULUM_SPEED_FILTER_ALPHA) * speed_lpf;

    float vel_err = target_cps - speed_lpf; /* 内环转速误差 */
    float cand_err_sum = err_sum + vel_err;
    if (cand_err_sum > PENDULUM_VEL_INT_MAX)
    {
        cand_err_sum = PENDULUM_VEL_INT_MAX;
    }
    else if (cand_err_sum < -PENDULUM_VEL_INT_MAX)
    {
        cand_err_sum = -PENDULUM_VEL_INT_MAX;
    }

    float pwm_f = DEFAULT_VELOCITY_KP * vel_err + DEFAULT_VELOCITY_KI * cand_err_sum; /* 内环 PI 浮点 PWM */
    if ((pwm_f > (float)MOTOR_PWM_SAFE_MAX && vel_err > 0.0f) ||
        (pwm_f < -(float)MOTOR_PWM_SAFE_MAX && vel_err < 0.0f))
    {
        pwm_f = DEFAULT_VELOCITY_KP * vel_err + DEFAULT_VELOCITY_KI * err_sum;
    }
    else
    {
        err_sum = cand_err_sum;
    }
    int32_t pwm = (int32_t)pwm_f;
    if (pwm > MOTOR_PWM_SAFE_MAX)
    {
        pwm = MOTOR_PWM_SAFE_MAX;
    }
    else if (pwm < -MOTOR_PWM_SAFE_MAX)
    {
        pwm = -MOTOR_PWM_SAFE_MAX;
    }
    hal_motor_set_pendulum(pwm);

    /* FireWater 数据格式: "ch0,ch1,ch2\n" -> 当前速度, 目标速度, PWM 输出 */
    int line_len = snprintf(line, sizeof(line), "%.1f,%.1f,%ld\n",
                            speed_lpf, target_cps, (long)pwm);
    if (line_len > 0)
    {
        test_uart_send(line); /* USART1 PA9 115200 输出 */
    }
    HAL_Delay(5U);
}

/* ================================ 13. 底盘左右轮前馈 + PI 速度闭环测试 ================================ */

/**
 * @brief 单轮速度前馈 + PI 控制器（与 mw_pendulum_ctrl.c 中 compute_wheel_pi 逻辑保持一致）
 */
static int32_t test_wheel_pi(float target_mm_s, float actual_mm_s, float *err_sum)
{
    if (fabsf(target_mm_s) < 1.0f && fabsf(actual_mm_s) < 5.0f)
    {
        *err_sum = 0.0f;
        return 0;
    }
    float err = target_mm_s - actual_mm_s; /* 轮速误差 mm/s */
    *err_sum += err;
    if (*err_sum > 3000.0f)
    {
        *err_sum = 3000.0f;
    }
    else if (*err_sum < -3000.0f)
    {
        *err_sum = -3000.0f;
    }
    float pwm_f = target_mm_s * CHASSIS_WHEEL_FF_GAIN +
                  CHASSIS_WHEEL_KP * err +
                  CHASSIS_WHEEL_KI * (*err_sum);
    if (pwm_f > (float)MOTOR_PWM_SAFE_MAX)
    {
        pwm_f = (float)MOTOR_PWM_SAFE_MAX;
    }
    else if (pwm_f < -(float)MOTOR_PWM_SAFE_MAX)
    {
        pwm_f = -(float)MOTOR_PWM_SAFE_MAX;
    }
    return (int32_t)pwm_f;
}

/**
 * @brief 左右轮分别以 DEFAULT_BASE_SPEED_MM_S 为目标做前馈 + PI 速度闭环测试
 * @note  数据按 FireWater 协议逐拍输出到 USART1(PA9,115200) 与 USART2(PA2,230400)：
 *        每行 6 通道 "左实际,左目标,左PWM,右实际,右目标,右PWM\n"（单位 mm/s, mm/s, PWM）
 */
static void test_wheel_speed_pid(void)
{
    static uint8_t init_flag = 0U;
    static uint32_t last_ms = 0U;   /* 上一次采样时刻，用于按真实间隔换算轮速 */
    static float spd_l = 0.0f;      /* 左轮滤波线速度 mm/s */
    static float spd_r = 0.0f;      /* 右轮滤波线速度 mm/s */
    static float sum_l = 0.0f;      /* 左轮速度积分累积 */
    static float sum_r = 0.0f;      /* 右轮速度积分累积 */
    const float target_mm_s = DEFAULT_BASE_SPEED_MM_S; /* 左右轮目标线速度 mm/s */
    char line[64];                  /* FireWater 波形单行缓冲 */

    if (!init_flag)
    {
        hal_encoder_init();
        hal_motor_init();
        init_flag = 1U;
        last_ms = HAL_GetTick();
    }

    uint32_t now_ms = HAL_GetTick();    /* 本次刻 */
    uint32_t dt_ms = now_ms - last_ms;  /* 两次采样实际间隔采样时 (ms) */
    if (dt_ms == 0U)
    {
        dt_ms = 1U;
    }
    last_ms = now_ms;

    const float mm_per_cnt = (float)(M_PI * WHEEL_DIAMETER_MM) / ENCODER_COUNTS_PER_REV; /* mm/cnt */
    /* 按实际采样间隔换算瞬时线速度 mm/s，避免串口阻塞导致的固定 dt 误差 */
    float raw_vl = (float)hal_encoder_get_left_delta() * mm_per_cnt * 1000.0f / (float)dt_ms;
    float raw_vr = (float)hal_encoder_get_right_delta() * mm_per_cnt * 1000.0f / (float)dt_ms;
    spd_l = WHEEL_SPEED_FILTER_ALPHA * raw_vl + (1.0f - WHEEL_SPEED_FILTER_ALPHA) * spd_l;
    spd_r = WHEEL_SPEED_FILTER_ALPHA * raw_vr + (1.0f - WHEEL_SPEED_FILTER_ALPHA) * spd_r;

    int32_t pwm_l = test_wheel_pi(target_mm_s, spd_l, &sum_l); /* 左轮 PWM */
    int32_t pwm_r = test_wheel_pi(target_mm_s, spd_r, &sum_r); /* 右轮 PWM */
    hal_motor_set_duty(pwm_l, pwm_r);

    /* FireWater 数据格式: "ch0,ch1,ch2,ch3,ch4,ch5\n" -> 左实际,左目标,左PWM,右实际,右目标,右PWM */
    int line_len = snprintf(line, sizeof(line), "%.1f,%.1f,%ld,%.1f,%.1f,%ld\n",
                            spd_l, target_mm_s, (long)pwm_l,
                            spd_r, target_mm_s, (long)pwm_r);
    if (line_len > 0)
    {
        test_uart_send(line); /* USART1 PA9 115200 输出 */
    }
    HAL_Delay(5U);
}

/* ================================ 14. 倒立摆串级直立控制测试 ================================ */

/**
 * @brief 纯倒立摆串级平衡测试（仅摆杆通道、底盘左右轮锁零，真实 TIM6 5ms 中断运行）
 * @note  初始化后调用 mw_interrupt_init() 启动 200Hz 中断执行按键扫描/姿态解算/循迹采样/串级控制，
 *        主循环按 FireWater 协议输出 6 通道波形（每行以 \n 结尾，USART1 115200 与 USART2 230400 双发）：
 *          ch0=内环目标转速(counts/s)    ch1=内环实际转速(counts/s)   ch2=内环 PWM 输出
 *          ch3=外环目标角度(固定 0°)      ch4=外环当前角度(deg)         ch5=外环输出(=ch0)
 *        上电/复位前须先手动扶正摆杆（|角度|<38° 且不在死区），倾倒后自动停机并停止发数据，需复位重来。
 */
static void test_pendulum_ctrl(void)
{
    static uint8_t init_flag = 0U;
    const float target_angle_deg = 0.0f; /* 外环直立目标角度固定为 0° */
    char line[64];                       /* FireWater 波形单行缓冲 */

    if (!init_flag)
    {
        hal_encoder_init();
        hal_motor_init();
        if (hal_angle_init() != 0)
        {
            HAL_Delay(500U);
            return;
        }
        test_load_default_params(&g_ctrl_params);
        memset(&g_sys_status, 0, sizeof(g_sys_status));
        memset(&g_attitude, 0, sizeof(g_attitude));
        memset(&g_track, 0, sizeof(g_track));
        mw_attitude_init(&g_attitude);
        if (mw_attitude_calibrate(&g_attitude) != 0)
        {
            HAL_Delay(500U);
            return;
        }
        mw_pendulum_ctrl_reset(&g_ctrl_state);
        g_sys_status.state = SYS_STATE_RUNNING;
        g_sys_status.run_mode = RUN_MODE_BALANCE;
        mw_interrupt_init(); /* 启动 TIM6 5ms 中断：按键/姿态/循迹/串级控制 */
        init_flag = 1U;
    }

    if (g_sys_status.state != SYS_STATE_RUNNING)
    {
        /* 倾倒/故障自动停机：保持静默，避免非数值文本污染 FireWater 数据流 */
        HAL_Delay(10U);
        return;
    }

    /* FireWater 数据格式: "ch0,ch1,ch2,ch3,ch4,ch5\n" */
    int line_len = snprintf(line, sizeof(line), "%.0f,%.0f,%ld,%.1f,%.2f,%.0f\n",
                            g_ctrl_state.pendulum_target_cps,  /* ch0 内环目标 (= 外环输出) */
                            g_ctrl_state.pendulum_speed_cps,   /* ch1 内环实际转速 */
                            (long)g_ctrl_state.motor_pwm_p,    /* ch2 内环 PWM 输出 */
                            target_angle_deg,                  /* ch3 外环目标角度 0° */
                            g_attitude.pendulum_angle_deg,     /* ch4 外环当前角度 */
                            g_ctrl_state.pendulum_target_cps); /* ch5 外环输出 (= 内环目标) */
    if (line_len > 0)
    {
        test_uart_send(line); /* USART1 PA9 115200 输出 */
    }
    HAL_Delay(1U);
}

/* ================================ 15. TIM6 5ms 中断节拍测试 ================================ */

/**
 * @brief 启动真实 TIM6 5ms 中断（mw_interrupt_init），每秒打印一次中断频率与实时倾角
 * @note  中断内 PIT_5ms_Callback 会完整执行按键/姿态/循迹/控制步进；READY 状态下电机保持停止
 */
static void test_pit_5ms(void)
{
    static uint8_t init_flag = 0U;
    static uint32_t last_ms = 0U;
    static uint32_t last_isr = 0U;

    if (!init_flag)
    {
        test_log("\r\n=== TEST_PIT_5MS: TIM6 200Hz ===\r\n");
        if (hal_angle_init() != 0)
        {
            test_log("hal_angle_init FAIL, retry...\r\n");
            HAL_Delay(500U);
            return;
        }
        memset(&g_sys_status, 0, sizeof(g_sys_status));
        memset(&g_attitude, 0, sizeof(g_attitude));
        memset(&g_track, 0, sizeof(g_track));
        test_load_default_params(&g_ctrl_params);
        mw_attitude_init(&g_attitude);
        mw_attitude_calibrate(&g_attitude);
        g_sys_status.state = SYS_STATE_READY;
        g_sys_status.screen_mode = SCREEN_MODE_HOME;
        mw_interrupt_init();
        last_ms = HAL_GetTick();
        last_isr = g_sys_status.ctrl_isr_cnt;
        init_flag = 1U;
    }

    if ((HAL_GetTick() - last_ms) >= 1000U)
    {
        uint32_t now_ms = HAL_GetTick();
        uint32_t now_isr = g_sys_status.ctrl_isr_cnt;
        uint32_t dt_ms = now_ms - last_ms;
        uint32_t d_isr = now_isr - last_isr;
        test_log("ISR=%lu/%lums => %.1f Hz, Ang=%+.2f\r\n",
                 (unsigned long)d_isr, (unsigned long)dt_ms,
                 (float)d_isr * 1000.0f / (float)dt_ms,
                 g_attitude.pendulum_angle_deg);
        last_ms = now_ms;
        last_isr = now_isr;
    }
    HAL_Delay(1U);
}

/* ================================ 16. 底盘纯循迹闭环测试 ================================ */

typedef struct
{
    uint16_t active_ms; /* 正在执行的开环单轮转弯剩余时长 (ms) */
    uint16_t cd_ms;     /* 转弯结束后的防连触发冷却倒计时 (ms) */
    int8_t dir;         /* +1=左轮正转右轮反转, -1=左轮反转右轮正转 */
} test_sharp_turn_t;

static void test_sharp_turn_reset(test_sharp_turn_t *st)
{
    st->active_ms = 0U;
    st->cd_ms = 0U;
    st->dir = 0;
}

/**
 * @brief 连续锐角/急弯开环单轮转弯步进（与 mw_pendulum_ctrl.c 逻辑完全一致）
 * @return 1=开环转弯接管左右轮目标速度, 0=未触发
 */
static uint8_t test_sharp_turn_step(test_sharp_turn_t *st,
                                    uint32_t dt_ms,
                                    const track_state_t *trk,
                                    float turn_kp,
                                    float *target_vl,
                                    float *target_vr)
{
    if (st->active_ms > 0U)
    {
        if (st->dir > 0)
        {
            *target_vl = SHARP_TURN_FWD_SPEED_MM_S;
            *target_vr = -SHARP_TURN_REV_SPEED_MM_S;
        }
        else
        {
            *target_vl = -SHARP_TURN_REV_SPEED_MM_S;
            *target_vr = SHARP_TURN_FWD_SPEED_MM_S;
        }
        if (st->active_ms > dt_ms)
        {
            st->active_ms = (uint16_t)(st->active_ms - dt_ms);
        }
        else
        {
            st->active_ms = 0U;
            st->cd_ms = SHARP_TURN_COOLDOWN_MS;
        }
        return 1U;
    }

    if (st->cd_ms > dt_ms)
    {
        st->cd_ms = (uint16_t)(st->cd_ms - dt_ms);
    }
    else
    {
        st->cd_ms = 0U;
    }

    uint8_t mid_cnt = ((trk->bits >> 5U) & 1U) + ((trk->bits >> 4U) & 1U) +
                      ((trk->bits >> 3U) & 1U) + ((trk->bits >> 2U) & 1U);
    uint8_t left_edge = ((trk->bits & 0x80U) != 0U && (trk->bits & 0x01U) == 0U) ? 1U : 0U;
    uint8_t right_edge = ((trk->bits & 0x01U) != 0U && (trk->bits & 0x80U) == 0U) ? 1U : 0U;

    if (SHARP_TURN_TIME_MS > 0U && st->cd_ms == 0U &&
        !trk->cross_line && mid_cnt <= 3U && (left_edge || right_edge))
    {
        float err_sign = left_edge ? -1.0f : 1.0f;
        float kp_sign = (turn_kp < 0.0f) ? -1.0f : 1.0f;
        float dir_val = TURN_OUTPUT_SIGN * kp_sign * err_sign;
        st->dir = (dir_val >= 0.0f) ? 1 : -1;
        st->active_ms = (SHARP_TURN_TIME_MS > dt_ms) ? (uint16_t)(SHARP_TURN_TIME_MS - dt_ms) : 0U;
        if (st->active_ms == 0U)
        {
            st->cd_ms = SHARP_TURN_COOLDOWN_MS;
        }
        if (st->dir > 0)
        {
            *target_vl = SHARP_TURN_FWD_SPEED_MM_S;
            *target_vr = -SHARP_TURN_REV_SPEED_MM_S;
        }
        else
        {
            *target_vl = -SHARP_TURN_REV_SPEED_MM_S;
            *target_vr = SHARP_TURN_FWD_SPEED_MM_S;
        }
        return 1U;
    }
    return 0U;
}

/**
 * @brief 纯循迹闭环测试：8 路循迹 -> 转向 PD -> 左右轮差速目标 -> 前馈+PI 轮速环 -> PWM 驱动左右轮
 * @note  - 只驱动底盘左右轮，倒立摆电机保持关闭（不参与控制，也不会因摆杆倾倒而停机）
 *        - 上电默认暂停：把小车放到黑线上，按一次 KEY1 开始循迹，再按一次 KEY1 急停；LED 亮=运行中
 *        - 每 5 拍按 FireWater 协议输出 8 通道到 USART1(PA9,115200) 与 USART2(PA2,230400)：
 *          "循迹偏差,转向差速(mm/s),左目标速度,左实际速度,右目标速度,右实际速度,左PWM,右PWM\n"
 *        - 参数取 app_config.h 默认值：TURN_KP/TURN_KD/BASE_SPEED/CHASSIS_WHEEL_KP/KI/FF_GAIN
 */
static void test_track_follow(void)
{
    static uint8_t init_flag = 0U;
    static uint8_t running = 0U;       /* 0=暂停(电机停), 1=循迹运行 */
    static uint8_t log_div = 0U;       /* 日志分频：每 5 个控制拍发送一帧波形 */
    static uint32_t last_ms = 0U;      /* 上一控制拍时刻 */
    static float spd_l = 0.0f;         /* 左轮滤波线速度 mm/s */
    static float spd_r = 0.0f;         /* 右轮滤波线速度 mm/s */
    static float sum_l = 0.0f;         /* 左轮速度环积分累积 */
    static float sum_r = 0.0f;         /* 右轮速度环积分累积 */
    static float prev_line_err = 0.0f; /* 上一拍循迹偏差，用于转向 PD 的 D 项 */
    static test_sharp_turn_t sharp_st = { 0 };
    static ctrl_params_t params;       /* 默认控制参数副本（转向/基础速度） */
    char line[80];                     /* FireWater 波形单行缓冲 */

    if (!init_flag)
    {
        hal_gpio_init();
        hal_encoder_init();
        hal_motor_init();
        test_load_default_params(&params);
        hal_motor_stop_all();
        init_flag = 1U;
        last_ms = HAL_GetTick();
    }

    /* KEY1 短按切换 暂停/开始循迹，LED 指示运行状态 */
    hal_key_scan_5ms();
    if (hal_key_take_short(KEY_1))
    {
        running = (uint8_t)(running ? 0U : 1U);
        hal_led_set(running);
        if (!running)
        {
            hal_motor_stop_all();
            sum_l = 0.0f;
            sum_r = 0.0f;
            spd_l = 0.0f;
            spd_r = 0.0f;
            prev_line_err = g_track.line_error;
            test_sharp_turn_reset(&sharp_st);
        }
        else
        {
            test_sharp_turn_reset(&sharp_st);
            last_ms = HAL_GetTick();
        }
    }

    if (!running)
    {
        hal_track_update(&g_track); /* 暂停时仍刷新循迹状态 */
        HAL_Delay(1U);
        return;
    }

    uint32_t now_ms = HAL_GetTick();    /* 本次控制拍时刻 */
    uint32_t dt_ms = now_ms - last_ms;  /* 实际控制周期 (ms) */
    if (dt_ms == 0U)
    {
        dt_ms = 1U;
    }
    last_ms = now_ms;

    /* 1. 8 路循迹采样 -> 加权偏差/丢线保持/直角横线标志 */
    hal_track_update(&g_track);

    /* 2. 左右轮编码器测速：按实际 dt 换算瞬时线速度并一阶低通 */
    const float mm_per_cnt = (float)(M_PI * WHEEL_DIAMETER_MM) / ENCODER_COUNTS_PER_REV; /* mm/cnt */
    float raw_vl = (float)hal_encoder_get_left_delta() * mm_per_cnt * 1000.0f / (float)dt_ms;
    float raw_vr = (float)hal_encoder_get_right_delta() * mm_per_cnt * 1000.0f / (float)dt_ms;
    spd_l = WHEEL_SPEED_FILTER_ALPHA * raw_vl + (1.0f - WHEEL_SPEED_FILTER_ALPHA) * spd_l;
    spd_r = WHEEL_SPEED_FILTER_ALPHA * raw_vr + (1.0f - WHEEL_SPEED_FILTER_ALPHA) * spd_r;

    /* 3. 锐角开环单轮转弯优先，否则执行转向外环 PD（与 mw_pendulum_ctrl.c 一致） */
    float turn_diff = 0.0f;
    float target_vl = 0.0f;
    float target_vr = 0.0f;
    if (test_sharp_turn_step(&sharp_st, dt_ms, &g_track, params.turn_kp, &target_vl, &target_vr))
    {
        turn_diff = target_vl - target_vr;
        prev_line_err = g_track.line_error;
    }
    else
    {
        float d_line = g_track.line_error - prev_line_err;
        prev_line_err = g_track.line_error;
        turn_diff = TURN_OUTPUT_SIGN * (params.turn_kp * g_track.line_error +
                                        params.turn_kd * d_line);
        target_vl = params.base_speed_mm_s + turn_diff; /* 左轮目标速度 mm/s */
        target_vr = params.base_speed_mm_s - turn_diff; /* 右轮目标速度 mm/s */
    }

    /* 4. 轮速内环：前馈 + PI -> PWM 并下发左右轮 */
    int32_t pwm_l = test_wheel_pi(target_vl, spd_l, &sum_l);
    int32_t pwm_r = test_wheel_pi(target_vr, spd_r, &sum_r);
    hal_motor_set_duty(pwm_l, pwm_r);

    /* 5. FireWater 8 通道波形（每 5 拍发一帧，减轻串口阻塞对控制周期影响） */
    if (++log_div >= 5U)
    {
        log_div = 0U;
        int line_len = snprintf(line, sizeof(line), "%.2f,%.0f,%.0f,%.0f,%.0f,%.0f,%ld,%ld\n",
                                g_track.line_error, turn_diff,
                                target_vl, spd_l, target_vr, spd_r,
                                (long)pwm_l, (long)pwm_r);
        if (line_len > 0)
        {
            test_uart_send(line); /* USART1 PA9 115200 输出 */
        }
    }
    HAL_Delay(5U);
}

/* ================================ 17. 纯底盘模3绕行测试 ================================ */

static const char *test_detour_mode_name(uint8_t mod3)
{
    switch (mod3)
    {
    case 0U:  return "M0 STRAIGHT";
    case 1U:  return "M1 LEFT";
    case 2U:  return "M2 RIGHT";
    default:  return "M? UNKNOWN";
    }
}

static const char *test_detour_state_name(uint8_t st)
{
    switch (st)
    {
    case 0U:  return "IDLE";
    case 1U:  return "WAIT";
    case 2U:  return "M0_GO";
    case 3U:  return "BACKUP";
    case 4U:  return "TURN1";
    case 5U:  return "STR1";
    case 6U:  return "TURN2";
    case 7U:  return "STR2";
    case 8U:  return "TURN3";
    case 9U:  return "REJOIN";
    case 10U: return "OFFSET";
    case 11U: return "ALIGN";
    default:  return "UNK";
    }
}

static void test_detour_oled_draw_header(uint8_t running, uint8_t mod3, uint8_t det_st)
{
    char buf[24];
    snprintf(buf, sizeof(buf), "TEST17 DETOUR [%s]", running ? "RUN " : "STOP");
    hal_oled_show_line(0U, buf);
    snprintf(buf, sizeof(buf), "Mode: %s", test_detour_mode_name(mod3));
    hal_oled_show_line(1U, buf);
    snprintf(buf, sizeof(buf), "St:%02u %s", (unsigned)det_st, test_detour_state_name(det_st));
    hal_oled_show_line(2U, buf);
}

static void test_detour_oled_draw_track(const track_state_t *trk)
{
    char bits[9];
    char buf[24];
    for (uint8_t i = 0U; i < 8U; i++)
    {
        bits[i] = ((trk->bits >> (7U - i)) & 1U) ? '1' : '0';
    }
    bits[8] = '\0';
    snprintf(buf, sizeof(buf), "Trk:%s e:%+5.2f", bits, trk->line_error);
    hal_oled_show_line(3U, buf);
}

/**
 * @brief 纯底盘数字绕行测试（不驱动倒立摆电机）：循迹 -> 遇全白(10×10白纸)停车模拟识别 -> 倒退绕纸/直行 -> 回线
 * @note  - 上电默认暂停，默认模拟动作取 TEST_DETOUR_MOD3 (0=直行压纸, 1=左绕, 2=右绕)
 *        - 按键：KEY1 启动/急停；停止态下 KEY2=直行(M0)、KEY3=左绕(M1)、KEY4=右绕(M2)
 *        - OLED：第0行运行状态，第1行当前模式，第2行绕行状态机（运行中仅在状态变化时刷新），第3行循迹（停止态 200ms 刷新）
 *        - 仅 USART2(PA2,230400) 按 FireWater 协议每 5 拍输出 8 通道：
 *          "绕行状态,循迹偏差,左目标,左实际,右目标,右实际,左PWM,右PWM\n"
 *          (状态: 0循迹 1白纸停车等待 2直行过纸 3倒退留净空 4转90 5横移 6回正 7长直行 8回转90 9垂直找线 10补前伸距 11原地回正)
 */
static void test_detour(void)
{
    static uint8_t init_flag = 0U;
    static uint8_t running = 0U;       /* 0=暂停, 1=运行 */
    static uint8_t detour_mod3 = (uint8_t)(TEST_DETOUR_MOD3 % 3U);
    static uint8_t last_det_st = 0xFFU;
    static uint32_t last_oled_ms = 0U;
    static uint8_t log_div = 0U;
    static uint32_t last_ms = 0U;
    static float spd_l = 0.0f;
    static float spd_r = 0.0f;
    static float sum_l = 0.0f;
    static float sum_r = 0.0f;
    static float prev_line_err = 0.0f;
    static test_sharp_turn_t sharp_st = { 0 };
    static ctrl_params_t params;
    char line[96];

    if (!init_flag)
    {
        hal_gpio_init();
        hal_encoder_init();
        hal_motor_init();
        hal_oled_init();
        hal_oled_clear();
        test_load_default_params(&params);
        hal_motor_stop_all();
        mw_detour_reset();
        detour_mod3 = (uint8_t)(TEST_DETOUR_MOD3 % 3U);
        last_det_st = mw_detour_get_state();
        test_detour_oled_draw_header(0U, detour_mod3, last_det_st);
        hal_oled_show_line(5U, "K1:Start/Stop");
        hal_oled_show_line(6U, "K2:Str K3:Lft K4:Rgt");
        hal_oled_show_line(7U, "White->Wait1s->Action");
        last_oled_ms = HAL_GetTick();
        init_flag = 1U;
        last_ms = last_oled_ms;
    }

    /* KEY1 短按切换 暂停/运行；停止态下 KEY2/KEY3/KEY4 切换 直行/左绕/右绕 */
    hal_key_scan_5ms();
    if (hal_key_take_short(KEY_2) && !running)
    {
        detour_mod3 = 0U;
        test_detour_oled_draw_header(0U, detour_mod3, mw_detour_get_state());
    }
    if (hal_key_take_short(KEY_3) && !running)
    {
        detour_mod3 = 1U;
        test_detour_oled_draw_header(0U, detour_mod3, mw_detour_get_state());
    }
    if (hal_key_take_short(KEY_4) && !running)
    {
        detour_mod3 = 2U;
        test_detour_oled_draw_header(0U, detour_mod3, mw_detour_get_state());
    }

    if (hal_key_take_short(KEY_1))
    {
        running = (uint8_t)(running ? 0U : 1U);
        hal_led_set(running);
        if (!running)
        {
            hal_motor_stop_all();
            mw_detour_reset();
            sum_l = 0.0f;
            sum_r = 0.0f;
            spd_l = 0.0f;
            spd_r = 0.0f;
            prev_line_err = g_track.line_error;
            test_sharp_turn_reset(&sharp_st);
        }
        else
        {
            hal_encoder_clear_all();
            mw_detour_reset();
            mw_detour_set_mock(1U, detour_mod3, DETOUR_MOCK_WAIT_MS);
            test_sharp_turn_reset(&sharp_st);
            sum_l = 0.0f;
            sum_r = 0.0f;
            spd_l = 0.0f;
            spd_r = 0.0f;
            prev_line_err = g_track.line_error;
            last_ms = HAL_GetTick();
        }
        last_det_st = mw_detour_get_state();
        test_detour_oled_draw_header(running, detour_mod3, last_det_st);
    }

    if (!running)
    {
        hal_track_update(&g_track);
        uint32_t now_idle = HAL_GetTick();
        if ((now_idle - last_oled_ms) >= 200U)
        {
            last_oled_ms = now_idle;
            test_detour_oled_draw_track(&g_track);
        }
        HAL_Delay(5U);
        return;
    }

    uint32_t now_ms = HAL_GetTick();
    uint32_t dt_ms = now_ms - last_ms;
    if (dt_ms == 0U)
    {
        dt_ms = 1U;
    }
    last_ms = now_ms;

    hal_track_update(&g_track);

    const float mm_per_cnt = (float)(M_PI * WHEEL_DIAMETER_MM) / ENCODER_COUNTS_PER_REV; /* mm/cnt */
    float dl_mm = (float)hal_encoder_get_left_delta() * mm_per_cnt;
    float dr_mm = (float)hal_encoder_get_right_delta() * mm_per_cnt;
    float raw_vl = dl_mm * 1000.0f / (float)dt_ms;
    float raw_vr = dr_mm * 1000.0f / (float)dt_ms;
    spd_l = WHEEL_SPEED_FILTER_ALPHA * raw_vl + (1.0f - WHEEL_SPEED_FILTER_ALPHA) * spd_l;
    spd_r = WHEEL_SPEED_FILTER_ALPHA * raw_vr + (1.0f - WHEEL_SPEED_FILTER_ALPHA) * spd_r;

    float target_vl = 0.0f;
    float target_vr = 0.0f;

    /* 优先级：正在执行的锐角开环单轮转弯 -> 绕行状态机 -> 锐角触发/正常循迹 PD */
    if (sharp_st.active_ms > 0U &&
        test_sharp_turn_step(&sharp_st, dt_ms, &g_track, params.turn_kp, &target_vl, &target_vr))
    {
        prev_line_err = g_track.line_error;
    }
    else if (mw_detour_step(dl_mm, dr_mm, (float)dt_ms / 1000.0f, &g_track, &target_vl, &target_vr))
    {
        prev_line_err = g_track.line_error; /* 回线后 PD 无扰切换 */
    }
    else if (test_sharp_turn_step(&sharp_st, dt_ms, &g_track, params.turn_kp, &target_vl, &target_vr))
    {
        prev_line_err = g_track.line_error;
    }
    else
    {
        float d_line = g_track.line_error - prev_line_err;
        prev_line_err = g_track.line_error;
        float turn_diff = TURN_OUTPUT_SIGN * (params.turn_kp * g_track.line_error +
                                              params.turn_kd * d_line);
        target_vl = params.base_speed_mm_s + turn_diff;
        target_vr = params.base_speed_mm_s - turn_diff;
    }

    /* 运行中仅在绕行状态编号变化时刷新第 2 行，避免软件 I2C 周期阻塞控制节拍 */
    uint8_t cur_det_st = mw_detour_get_state();
    if (cur_det_st != last_det_st)
    {
        char buf[24];
        last_det_st = cur_det_st;
        snprintf(buf, sizeof(buf), "St:%02u %s", (unsigned)cur_det_st, test_detour_state_name(cur_det_st));
        hal_oled_show_line(2U, buf);
    }

    int32_t pwm_l = test_wheel_pi(target_vl, spd_l, &sum_l);
    int32_t pwm_r = test_wheel_pi(target_vr, spd_r, &sum_r);
    hal_motor_set_duty(pwm_l, pwm_r);

    if (++log_div >= 5U)
    {
        log_div = 0U;
        int line_len = snprintf(line, sizeof(line), "%u,%.2f,%.0f,%.0f,%.0f,%.0f,%ld,%ld\n",
                                (unsigned)cur_det_st, g_track.line_error,
                                target_vl, spd_l, target_vr, spd_r,
                                (long)pwm_l, (long)pwm_r);
        if (line_len > 0)
        {
            test_uart_send(line); /* USART1 PA9 115200 输出 */
        }
    }
    HAL_Delay(5U);
}

/* ================================ 统一测试入口 ================================ */

/**
 * @brief 按测试编号分发到对应模块的测试函数（主循环反复调用）
 */
void app_test_run(test_type_t type)
{
    switch (type)
    {
    case TEST_UART:
        test_uart();
        break;
    case TEST_LED:
        test_led();
        break;
    case TEST_KEY:
        test_key();
        break;
    case TEST_BUZZER:
        test_buzzer();
        break;
    case TEST_ANGLE_ADC:
        test_angle_adc();
        break;
    case TEST_ATTITUDE:
        test_attitude();
        break;
    case TEST_TRACK:
        test_track();
        break;
    case TEST_ENCODER:
        test_encoder();
        break;
    case TEST_MOTOR:
        test_motor();
        break;
    case TEST_OLED:
        test_oled();
        break;
    case TEST_FLASH:
        test_flash();
        break;
    case TEST_PEND_SPEED_PID:
        test_pend_speed_pid();
        break;
    case TEST_WHEEL_SPEED_PID:
        test_wheel_speed_pid();
        break;
    case TEST_PENDULUM_CTRL:
        test_pendulum_ctrl();
        break;
    case TEST_PIT_5MS:
        test_pit_5ms();
        break;
    case TEST_TRACK_FOLLOW:
        test_track_follow();
        break;
    case TEST_DETOUR:
        test_detour();
        break;
    default:
        test_uart_send("Invalid test type! set APP_TEST_ENABLE=1 & APP_TEST_TYPE=1..17\r\n");
        HAL_Delay(500U);
        break;
    }
}
