#include "hal_gpio.h"
#include "app_config.h"

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t pin;
} gpio_pin_desc_t;

typedef struct
{
    uint16_t hold_ticks;
    uint8_t long_fired;
    volatile uint8_t short_event;
    volatile uint8_t long_event;
    volatile key_state_t state;
} key_runtime_t;

static const gpio_pin_desc_t s_key_pins[KEY_NUM] = {
    { KEY1_PORT, KEY1_PIN },
    { KEY2_PORT, KEY2_PIN },
    { KEY3_PORT, KEY3_PIN },
    { KEY4_PORT, KEY4_PIN }
};

static key_runtime_t s_keys[KEY_NUM] = { 0 };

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

void hal_led_set(uint8_t on)
{
    HAL_GPIO_WritePin(LED1_PORT, LED1_PIN, on ? LED1_ON_LEVEL : LED1_OFF_LEVEL);
}

void hal_led_toggle(void)
{
    HAL_GPIO_TogglePin(LED1_PORT, LED1_PIN);
}

void hal_buzzer_set(uint8_t on)
{
    HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, on ? BUZZER_ON_LEVEL : BUZZER_OFF_LEVEL);
}

void hal_key_scan_5ms(void)
{
    for (uint8_t i = 0; i < KEY_NUM; i++)
    {
        GPIO_PinState raw = HAL_GPIO_ReadPin(s_key_pins[i].port, s_key_pins[i].pin);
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

uint8_t hal_key_take_short(key_id_t key)
{
    if (key >= KEY_NUM)
    {
        return 0U;
    }
    uint8_t evt = s_keys[key].short_event;
    if (evt)
    {
        s_keys[key].short_event = 0U;
    }
    return evt;
}

uint8_t hal_key_take_long(key_id_t key)
{
    if (key >= KEY_NUM)
    {
        return 0U;
    }
    uint8_t evt = s_keys[key].long_event;
    if (evt)
    {
        s_keys[key].long_event = 0U;
    }
    return evt;
}

key_state_t hal_key_get_state(key_id_t key)
{
    if (key >= KEY_NUM)
    {
        return KEY_RELEASE;
    }
    return s_keys[key].state;
}
