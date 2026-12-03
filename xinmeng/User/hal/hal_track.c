#include "hal_track.h"
#include "app_config.h"

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t pin;
} track_pin_t;

/* 从左到右依次为: PB5, PB4, PB3, PD7, PD2, PD0, PC11, PA8 */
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

static const float s_track_weights[TRACK_SENSOR_NUM] = {
    -3.5f, -2.5f, -1.5f, -0.5f, 0.5f, 1.5f, 2.5f, 3.5f
};

void hal_track_init(void)
{
    /* 确保 PC11 在未由 CubeMX 显式设置上拉/下拉时也为浮空输入 */
    GPIO_InitTypeDef GPIO_InitStruct = { 0 };
    __HAL_RCC_GPIOC_CLK_ENABLE();
    GPIO_InitStruct.Pin = GPIO_PIN_11;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
}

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
    /* 横向起跑/终点全黑线：传感器中心及左右外侧同时有黑线且数量 >= 6 */
    out->cross_line = (count >= 6U && (bits & 0x80U) && (bits & 0x01U)) ? 1U : 0U;

    /* 识别 90 度直角弯：单侧多路(>=3路，至多6路)压线且对侧边缘无黑线 */
    uint8_t left_cnt = ((bits >> 7U) & 1U) + ((bits >> 6U) & 1U) + ((bits >> 5U) & 1U) + ((bits >> 4U) & 1U);
    uint8_t right_cnt = ((bits >> 3U) & 1U) + ((bits >> 2U) & 1U) + ((bits >> 1U) & 1U) + (bits & 1U);

    if (count >= CORNER_DETECT_MIN_BITS && count <= 6U &&
        left_cnt >= CORNER_DETECT_MIN_BITS && (bits & 0x01U) == 0U && (bits & 0x80U))
    {
        out->corner_dir = 1U; /* 左直角 */
    }
    else if (count >= CORNER_DETECT_MIN_BITS && count <= 6U &&
             right_cnt >= CORNER_DETECT_MIN_BITS && (bits & 0x80U) == 0U && (bits & 0x01U))
    {
        out->corner_dir = 2U; /* 右直角 */
    }
    else
    {
        out->corner_dir = 0U;
    }

    if (count > 0U)
    {
        out->line_lost = 0U;
        out->line_error = weighted_sum / (float)count;
        out->last_valid_error = out->line_error;
    }
    else
    {
        out->line_lost = 1U;
        /* 短暂脱线时保持最后一次有效方向的饱和偏置，防止直角弯甩飞 */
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
