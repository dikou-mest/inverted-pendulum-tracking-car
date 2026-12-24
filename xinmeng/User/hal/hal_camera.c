/**
 * @file    hal_camera.c
 * @brief   视觉数字识别模块串口帧解析实现 (USART1, 5 字节帧 AA d1 d2 d3 55)
 */
#include "hal_camera.h"
#include "app_config.h"
#include "usart.h"

typedef enum
{
    CAM_WAIT_HEAD = 0, /* 等待帧头 0xAA */
    CAM_WAIT_D1,       /* 等待百位 0x00~0x09 */
    CAM_WAIT_D2,       /* 等待十位 0x00~0x09 */
    CAM_WAIT_D3,       /* 等待个位 0x00~0x09 */
    CAM_WAIT_TAIL      /* 等待帧尾 0x55 */
} cam_parse_state_t;

static volatile cam_parse_state_t s_parse_state = CAM_WAIT_HEAD;
static volatile uint8_t s_d1 = 0U;
static volatile uint8_t s_d2 = 0U;
static volatile uint8_t s_d3 = 0U;
static volatile uint8_t s_frame_ready = 0U; /* 1=已收到完整有效帧待读取 */
static volatile uint8_t s_latest_d1 = 0U;
static volatile uint8_t s_latest_d2 = 0U;
static volatile uint8_t s_latest_d3 = 0U;
static volatile uint8_t s_latest_mod3 = 0U;
static uint8_t s_rx_byte = 0U; /* 中断接收单字节暂存 */

/**
 * @brief 初始化 USART1 帧解析状态机、清除残留溢出/缓冲字节并开启单字节中断接收
 */
void hal_camera_init(void)
{
    hal_camera_reset();
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    __HAL_UART_CLEAR_FEFLAG(&huart1);
    __HAL_UART_CLEAR_NEFLAG(&huart1);
    __HAL_UART_CLEAR_PEFLAG(&huart1);
    while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_RXNE) != RESET)
    {
        (void)(huart1.Instance->DR & 0xFFU);
    }
    HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1U);
}

/**
 * @brief USART1 单字节接收完成中断入口：先重装下一次中断接收，再喂入帧解析状态机
 */
void hal_camera_rx_cplt_isr(void)
{
    uint8_t byte = s_rx_byte;
    HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1U);
    hal_camera_on_rx(byte);
}

/**
 * @brief USART1 硬件错误恢复：清除 ORE/FE/NE/PE 标志、重置帧同步并重新开启接收中断
 */
void hal_camera_error_isr(void)
{
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    __HAL_UART_CLEAR_FEFLAG(&huart1);
    __HAL_UART_CLEAR_NEFLAG(&huart1);
    __HAL_UART_CLEAR_PEFLAG(&huart1);
    s_parse_state = CAM_WAIT_HEAD;
    HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1U);
}

/**
 * @brief 复位帧解析状态机与未读标志
 */
void hal_camera_reset(void)
{
    uint32_t primask = __get_PRIMASK(); /* 保存总中断状态 */
    __disable_irq();
    s_parse_state = CAM_WAIT_HEAD;
    s_d1 = 0U;
    s_d2 = 0U;
    s_d3 = 0U;
    s_frame_ready = 0U;
    if (primask == 0U)
    {
        __enable_irq();
    }
}

/**
 * @brief 串口接收字节状态机：AA d1 d2 d3 55
 * @note  任何位置出现新的 0xAA 都重新按帧头处理，d 值超出 0~9 或帧尾不符即丢弃该帧
 */
void hal_camera_on_rx(uint8_t byte)
{
    switch (s_parse_state)
    {
    case CAM_WAIT_HEAD:
        if (byte == CAMERA_FRAME_HEAD)
        {
            s_parse_state = CAM_WAIT_D1;
        }
        break;

    case CAM_WAIT_D1:
        if (byte <= 0x09U)
        {
            s_d1 = byte;
            s_parse_state = CAM_WAIT_D2;
        }
        else
        {
            s_parse_state = (byte == CAMERA_FRAME_HEAD) ? CAM_WAIT_D1 : CAM_WAIT_HEAD;
        }
        break;

    case CAM_WAIT_D2:
        if (byte <= 0x09U)
        {
            s_d2 = byte;
            s_parse_state = CAM_WAIT_D3;
        }
        else
        {
            s_parse_state = (byte == CAMERA_FRAME_HEAD) ? CAM_WAIT_D1 : CAM_WAIT_HEAD;
        }
        break;

    case CAM_WAIT_D3:
        if (byte <= 0x09U)
        {
            s_d3 = byte;
            s_parse_state = CAM_WAIT_TAIL;
        }
        else
        {
            s_parse_state = (byte == CAMERA_FRAME_HEAD) ? CAM_WAIT_D1 : CAM_WAIT_HEAD;
        }
        break;

    case CAM_WAIT_TAIL:
        if (byte == CAMERA_FRAME_TAIL)
        {
            /* 校验帧尾通过，保存本次识别结果并计算模 3 */
            s_latest_d1 = s_d1;
            s_latest_d2 = s_d2;
            s_latest_d3 = s_d3;
            s_latest_mod3 = (uint8_t)(((uint16_t)s_d1 * 100U + (uint16_t)s_d2 * 10U + (uint16_t)s_d3) % 3U);
            s_frame_ready = 1U;
            s_parse_state = CAM_WAIT_HEAD;
        }
        else
        {
            s_parse_state = (byte == CAMERA_FRAME_HEAD) ? CAM_WAIT_D1 : CAM_WAIT_HEAD;
        }
        break;

    default:
        s_parse_state = CAM_WAIT_HEAD;
        break;
    }
}

/**
 * @brief 取出一帧最新三位数结果并清除新帧标志（读改写期间短关中断防竞态）
 */
uint8_t hal_camera_take_digits(uint8_t *d1, uint8_t *d2, uint8_t *d3, uint8_t *mod3)
{
    uint8_t ok = 0U;
    uint32_t primask = __get_PRIMASK();

    if (d1 == NULL || d2 == NULL || d3 == NULL || mod3 == NULL)
    {
        return 0U;
    }

    __disable_irq();
    if (s_frame_ready)
    {
        *d1 = s_latest_d1;
        *d2 = s_latest_d2;
        *d3 = s_latest_d3;
        *mod3 = s_latest_mod3;
        s_frame_ready = 0U;
        ok = 1U;
    }
    if (primask == 0U)
    {
        __enable_irq();
    }
    return ok;
}
