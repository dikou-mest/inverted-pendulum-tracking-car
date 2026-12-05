/**
 * @file    hal_gpio.c
 * @brief   LED、蜂鸣器控制及 4 按键 5ms 周期消抖/长短按识别实现
 * @note    短按判定时机为“按下满 20ms 后再松手且未达到 500ms”，
 *          长按判定时机为“持续按下满 500ms 立即触发一次”，两者互斥避免松手误触发短按。
 */
#include "hal_gpio.h"
#include "app_config.h"

typedef struct
{
    GPIO_TypeDef *port; /* 按键所在 GPIO 端口 */
    uint16_t pin;       /* 按键对应 GPIO 引脚 */
} gpio_pin_desc_t;

typedef struct
{
    uint16_t hold_ticks;             /* 连续按下 5ms 节拍计数 */
    uint8_t long_fired;              /* 1=本次按压已触发过长按事件，松手不再报短按 */
    volatile uint8_t short_event;    /* 短按事件挂起标志 */
    volatile uint8_t long_event;     /* 长按事件挂起标志 */
    volatile key_state_t state;      /* 当前实时按压状态 */
} key_runtime_t;

static const gpio_pin_desc_t s_key_pins[KEY_NUM] = { /* 4 路独立按键硬件引脚表 */
    { KEY1_PORT, KEY1_PIN },
    { KEY2_PORT, KEY2_PIN },
    { KEY3_PORT, KEY3_PIN },
    { KEY4_PORT, KEY4_PIN }
};

static key_runtime_t s_keys[KEY_NUM] = { 0 }; /* 各按键运行时状态数组 */

/**
 * @brief 清空按键运行态并关闭声光外设
 */
void hal_gpio_init(void)
{
    for (uint8_t i = 0; i < KEY_NUM; i++)
    {
        s_keys[i].hold_ticks = 0U;
        s_keys[i].long_fired = 0U;
        s_keys[i].short_event = 0U;
        s_keys[i].long_event = 0U;
        s_keys[i].state = KEY_RELEASE;
    }

    hal_led_set(0U);
    hal_buzzer_set(0U);
}

/**
 * @brief 控制 LED 亮灭
 */
void hal_led_set(uint8_t on)
{
    HAL_GPIO_WritePin(LED1_PORT, LED1_PIN, on ? LED1_ON_LEVEL : LED1_OFF_LEVEL);
}

/**
 * @brief 翻转 LED 状态
 */
void hal_led_toggle(void)
{
    HAL_GPIO_TogglePin(LED1_PORT, LED1_PIN);
}

/**
 * @brief 控制有源蜂鸣器（低电平有效）
 */
void hal_buzzer_set(uint8_t on)
{
    HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, on ? BUZZER_ON_LEVEL : BUZZER_OFF_LEVEL);
}

/**
 * @brief 5ms 周期扫描全部 4 路按键，生成短按与长按标志
 */
void hal_key_scan_5ms(void)
{
    for (uint8_t i = 0; i < KEY_NUM; i++)
    {
        GPIO_PinState raw = HAL_GPIO_ReadPin(s_key_pins[i].port, s_key_pins[i].pin); /* 当前 IO 原始电平 */
        if (raw == KEY_ACTIVE_LEVEL)
        {
            if (s_keys[i].hold_ticks < 0xFFFFU)
            {
                s_keys[i].hold_ticks++;
            }

            if (s_keys[i].hold_ticks >= KEY_LONG_PRESS_TICKS)
            {
                s_keys[i].state = KEY_LONG_PRESS;
                if (!s_keys[i].long_fired)
                {
                    s_keys[i].long_fired = 1U;
                    s_keys[i].long_event = 1U;
                }
            }
            else if (s_keys[i].hold_ticks >= KEY_DEBOUNCE_TICKS)
            {
                s_keys[i].state = KEY_SHORT_PRESS;
            }
        }
        else
        {
            /* 只有未触发长按且超过 20ms 消抖时间才在松手瞬间置位短按事件 */
            if (s_keys[i].hold_ticks >= KEY_DEBOUNCE_TICKS && !s_keys[i].long_fired)
            {
                s_keys[i].short_event = 1U;
            }
            s_keys[i].hold_ticks = 0U;
            s_keys[i].long_fired = 0U;
            s_keys[i].state = KEY_RELEASE;
        }
    }
}

/**
 * @brief 读取并清除短按事件标志
 */
uint8_t hal_key_take_short(key_id_t key)
{
    if (key >= KEY_NUM)
    {
        return 0U;
    }
    uint8_t evt = s_keys[key].short_event; /* 暂存短按待消费事件 */
    if (evt)
    {
        s_keys[key].short_event = 0U;
    }
    return evt;
}

/**
 * @brief 读取并清除长按事件标志
 */
uint8_t hal_key_take_long(key_id_t key)
{
    if (key >= KEY_NUM)
    {
        return 0U;
    }
    uint8_t evt = s_keys[key].long_event; /* 暂存长按待消费事件 */
    if (evt)
    {
        s_keys[key].long_event = 0U;
    }
    return evt;
}

/**
 * @brief 获取按键实时消抖状态
 */
key_state_t hal_key_get_state(key_id_t key)
{
    if (key >= KEY_NUM)
    {
        return KEY_RELEASE;
    }
    return s_keys[key].state;
}
