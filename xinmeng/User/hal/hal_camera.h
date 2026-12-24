/**
 * @file    hal_camera.h
 * @brief   视觉数字识别模块串口帧接收接口 (USART1: PA9=TX, PA10=RX, 115200 8N1)
 * @note    帧格式（5 字节）: 0xAA d1 d2 d3 0x55
 *          d1/d2/d3 分别为百位/十位/个位数值 (0x00~0x09，非 ASCII)；
 *          例: 123 -> AA 01 02 03 55；12 -> AA 00 01 02 55。
 */
#ifndef __HAL_CAMERA_H__
#define __HAL_CAMERA_H__

#include "common_typedef.h"

/**
 * @brief 初始化 USART1 帧解析状态机并开启单字节中断接收
 */
void hal_camera_init(void);

/**
 * @brief USART1 单字节中断接收完成处理（由 hal_uart.c 的 HAL_UART_RxCpltCallback 调用）
 */
void hal_camera_rx_cplt_isr(void);

/**
 * @brief USART1 接收错误恢复处理（由 hal_uart.c 的 HAL_UART_ErrorCallback 调用）
 */
void hal_camera_error_isr(void);

/**
 * @brief 串口中断接收回调中逐字节喂入（协议状态机：0xAA d1 d2 d3 0x55）
 */
void hal_camera_on_rx(uint8_t byte);

/**
 * @brief 取出一帧最新识别成功的三位数（读取后自动清除“新帧”标志）
 * @param d1/d2/d3 [out] 百/十/个位 (0~9)
 * @param mod3     [out] (100*d1 + 10*d2 + d3) % 3 的结果 (0~2)
 * @return 1=取到新帧, 0=暂无新帧
 */
uint8_t hal_camera_take_digits(uint8_t *d1, uint8_t *d2, uint8_t *d3, uint8_t *mod3);

/**
 * @brief 复位帧解析状态机与未读标志（重新同步到帧头）
 */
void hal_camera_reset(void);

#endif /* __HAL_CAMERA_H__ */
