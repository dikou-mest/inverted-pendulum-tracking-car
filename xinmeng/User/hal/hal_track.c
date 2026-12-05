/**
 * @file    hal_track.c
 * @brief   8 路数字灰度循迹采集、加权重心偏差与正方形跑道直角特征识别实现
 * @note    传感器布局（车尾向前看，从左到右）：
 *          bit7(PB5)=-3.5, bit6(PB4)=-2.5, bit5(PB3)=-1.5, bit4(PD7)=-0.5,
 *          bit3(PD2)=+0.5, bit2(PD0)=+1.5, bit1(PC11)=+2.5, bit0(PA8)=+3.5。
 *          压黑线为高电平 (TRACK_BLACK_LEVEL = GPIO_PIN_SET)。
 */
#include "hal_track.h"
#include "app_config.h"

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t pin;
} track_pin_t;

/* 从左到右依次对应 bit7 -> bit0 */
static const track_pin_t s_track_pins[TRACK_SENSOR_NUM] = {
    { GPIOB, GPIO_PIN_5 },   /* idx 0 -> bit7 (最左) */
    { GPIOB, GPIO_PIN_4 },   /* idx 1 -> bit6 */
    { GPIOB, GPIO_PIN_3 },   /* idx 2 -> bit5 */
    { GPIOD, GPIO_PIN_7 },   /* idx 3 -> bit4 */
    { GPIOD, GPIO_PIN_2 },   /* idx 4 -> bit3 */
    { GPIOD, GPIO_PIN_0 },   /* idx 5 -> bit2 */
    { GPIOC, GPIO_PIN_11 },  /* idx 6 -> bit1 */
    { GPIOA, GPIO_PIN_8 }    /* idx 7 -> bit0 (最右) */
};

/* 对称重心加权系数，总有效偏差区间为 [-3.5, +3.5] */
static const float s_track_weights[TRACK_SENSOR_NUM] = {
    -3.5f, -2.5f, -1.5f, -0.5f, 0.5f, 1.5f, 2.5f, 3.5f
};

/**
 * @brief 补齐 PC11 输入模式初始化（其余 7 路已由 CubeMX 配置为浮空输入）
 */
void hal_track_init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = { 0 };
    __HAL_RCC_GPIOC_CLK_ENABLE();
    GPIO_InitStruct.Pin = GPIO_PIN_11;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
}

/**
 * @brief 采样 8 路电平并识别黑线偏差、横线及左右 90° 直角特征
 */
void hal_track_update(track_state_t *out)
{
    if (out == NULL)
    {
        return;
    }

    uint8_t bits = 0U;
    uint8_t count = 0U;
    float weighted_sum = 0.0f;

    for (uint8_t i = 0; i < TRACK_SENSOR_NUM; i++)
    {
        if (HAL_GPIO_ReadPin(s_track_pins[i].port, s_track_pins[i].pin) == TRACK_BLACK_LEVEL)
        {
            bits |= (uint8_t)(1U << (7U - i));
            weighted_sum += s_track_weights[i];
            count++;
        }
    }

    out->bits = bits;
    out->active_count = count;

    /* 横向起跑/终点全黑线判定：压线总数 >= 6 且最左(bit7)与最右(bit0)同时为黑 */
    out->cross_line = (count >= 6U && (bits & 0x80U) && (bits & 0x01U)) ? 1U : 0U;

    /* 识别 90° 直角弯特征：
     * - 左直角：左半区至少 3 路且最左端(bit7)压线，同时最右端(bit0)为空白；
     * - 右直角：右半区至少 3 路且最右端(bit0)压线，同时最左端(bit7)为空白。 */
    uint8_t left_cnt = ((bits >> 7U) & 1U) + ((bits >> 6U) & 1U) + ((bits >> 5U) & 1U) + ((bits >> 4U) & 1U);
    uint8_t right_cnt = ((bits >> 3U) & 1U) + ((bits >> 2U) & 1U) + ((bits >> 1U) & 1U) + (bits & 1U);

    if (count >= CORNER_DETECT_MIN_BITS && count <= 6U &&
        left_cnt >= CORNER_DETECT_MIN_BITS && (bits & 0x01U) == 0U && (bits & 0x80U))
    {
        out->corner_dir = 1U; /* 左直角特征 */
    }
    else if (count >= CORNER_DETECT_MIN_BITS && count <= 6U &&
             right_cnt >= CORNER_DETECT_MIN_BITS && (bits & 0x80U) == 0U && (bits & 0x01U))
    {
        out->corner_dir = 2U; /* 右直角特征 */
    }
    else
    {
        out->corner_dir = 0U;
    }

    /* 赛道重心偏差与丢线保护 */
    if (count > 0U)
    {
        out->line_lost = 0U;
        out->line_error = weighted_sum / (float)count;
        out->last_valid_error = out->line_error;
    }
    else
    {
        out->line_lost = 1U;
        /* 短暂脱线时维持上次有效转向方向的极限偏差 (±3.5)，帮助车头快速找回急弯黑线 */
        if (out->last_valid_error > 0.3f)
        {
            out->line_error = 3.5f;
        }
        else if (out->last_valid_error < -0.3f)
        {
            out->line_error = -3.5f;
        }
        else
        {
            out->line_error = 0.0f;
        }
    }
}
