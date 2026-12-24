/**
 * @file    hal_track.c
 * @brief   8 路数字灰度循迹采集、加权重心偏差与正方形跑道直角特征识别实现
 * @note    传感器布局（车尾向前看，从左到右，实测左右方向与原理图引脚顺序相反，已按实车倒序排布）：
 *          bit7(PA8)=-12.0, bit6(PC11)=-3.5, bit5(PD0)=-1.5, bit4(PD2)=-0.5,
 *          bit3(PD7)=+0.5, bit2(PB3)=+1.5, bit1(PB4)=+3.5, bit0(PB5)=+12.0。
 *          压黑线为低电平 (TRACK_BLACK_LEVEL = GPIO_PIN_RESET)。
 */
#include "hal_track.h"
#include "app_config.h"

typedef struct
{
    GPIO_TypeDef *port; /* 循迹传感器 GPIO 端口 */
    uint16_t pin;       /* 循迹传感器 GPIO 引脚 */
} track_pin_t;

/* 从左到右依次对应 bit7 -> bit0（实车左右方向与原工程相反，已倒序） */
static const track_pin_t s_track_pins[TRACK_SENSOR_NUM] = {
    { GPIOA, GPIO_PIN_8 },   /* idx 0 -> bit7 (最左) */
    { GPIOC, GPIO_PIN_11 },  /* idx 1 -> bit6 */
    { GPIOD, GPIO_PIN_0 },   /* idx 2 -> bit5 */
    { GPIOD, GPIO_PIN_2 },   /* idx 3 -> bit4 */
    { GPIOD, GPIO_PIN_7 },   /* idx 4 -> bit3 */
    { GPIOB, GPIO_PIN_3 },   /* idx 5 -> bit2 */
    { GPIOB, GPIO_PIN_4 },   /* idx 6 -> bit1 */
    { GPIOB, GPIO_PIN_5 }    /* idx 7 -> bit0 (最右) */
};

/* 对称重心加权系数，总有效偏差区间为 [-12.0, +12.0]（外侧两档加重以增强急弯回正力度） */
static const float s_track_weights[TRACK_SENSOR_NUM] = {
    -5.0f, -3.5f, -1.5f, -0.5f, 0.5f, 1.5f, 3.5f, 5.0f
};

/**
 * @brief 采样 8 路电平并识别黑线偏差、横线及左右 90° 直角特征（GPIO 引脚已由 CubeMX MX_GPIO_Init 统一初始化）
 */
void hal_track_update(track_state_t *out)
{
    if (out == NULL)
    {
        return;
    }

    uint8_t bits = 0U;          /* 8 路压缩位图 (bit7 最左 .. bit0 最右) */
    uint8_t count = 0U;         /* 压线传感器总计数 */
    float weighted_sum = 0.0f;  /* 命中传感器权重总和 */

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

    /* 分区计数：左半区(bit7~4)、右半区(bit3~0)、中区(bit5~2) */
    uint8_t left_cnt  = ((bits >> 7U) & 1U) + ((bits >> 6U) & 1U) + ((bits >> 5U) & 1U) + ((bits >> 4U) & 1U);
    uint8_t right_cnt = ((bits >> 3U) & 1U) + ((bits >> 2U) & 1U) + ((bits >> 1U) & 1U) + (bits & 1U);
    uint8_t mid_cnt   = ((bits >> 5U) & 1U) + ((bits >> 4U) & 1U) + ((bits >> 3U) & 1U) + ((bits >> 2U) & 1U);

    /* 横向起跑/终点停车黑线判定（兼容偏角与单路漏检，不与单侧直角/锐角混淆）：
     * 左右半区均至少 2 路压黑、中区至少 3 路压黑，且总压线 >= 6 或（>= 5 且左右外区 bit7|6、bit1|0 均有压线） */
    uint8_t both_halves = (left_cnt >= 2U && right_cnt >= 2U) ? 1U : 0U;
    uint8_t wide_span   = ((bits & 0xC0U) != 0U && (bits & 0x03U) != 0U) ? 1U : 0U;
    out->cross_line = (both_halves && mid_cnt >= 3U &&
                       (count >= 6U || (count >= 5U && wide_span))) ? 1U : 0U;

    /* 识别 90° 直角弯特征（与 cross_line 互斥，防止停车线被误计为拐角）：
     * - 左直角：左半区至少 3 路且最左端(bit7)压线，同时最右端(bit0)为空白；
     * - 右直角：右半区至少 3 路且最右端(bit0)压线，同时最左端(bit7)为空白。 */
    if (!out->cross_line && count >= CORNER_DETECT_MIN_BITS && count <= 6U &&
        left_cnt >= CORNER_DETECT_MIN_BITS && (bits & 0x01U) == 0U && (bits & 0x80U))
    {
        out->corner_dir = 1U; /* 左直角特征 */
    }
    else if (!out->cross_line && count >= CORNER_DETECT_MIN_BITS && count <= 6U &&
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
        if (out->cross_line)
        {
            /* 经过横向起终点线时直行通过，避免个别探头漏检触发转向抖动 */
            out->line_error = 0.0f;
        }
        else
        {
            out->line_error = weighted_sum / (float)count;
        }
        out->last_valid_error = out->line_error;
    }
    else
    {
        out->line_lost = 1U;
        /* 短暂脱线时维持上次有效转向方向的极限偏差 (±12.0)，帮助车头快速找回急弯黑线 */
        if (out->last_valid_error > 0.3f)
        {
            out->line_error = 12.0f;
        }
        else if (out->last_valid_error < -0.3f)
        {
            out->line_error = -12.0f;
        }
        else
        {
            out->line_error = 0.0f;
        }
    }
}
