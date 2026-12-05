/**
 * @file    hal_uart.h
 * @brief   蓝牙调试串口 USART2 (PA2/PA3, 230400bps) 通信、指令解析与遥测输出接口
 */
#ifndef __HAL_UART_H__
#define __HAL_UART_H__

#include "common_typedef.h"

/**
 * @brief 初始化环形接收缓冲并开启 USART2 单字节中断接收
 */
void hal_uart_init(void);

/**
 * @brief 阻塞式发送以 '\0' 结尾的调试字符串（超时 10ms，在主循环调用）
 */
void hal_uart_send_string(const char *str);

/**
 * @brief 主循环非阻塞轮询解析蓝牙串口命令行，并按周期发送遥测数据（若开启 TEL=1）
 */
void hal_uart_poll_commands(ctrl_params_t *params,
                            const attitude_state_t *att,
                            const pendulum_ctrl_state_t *ctrl,
                            const track_state_t *trk,
                            system_status_t *sys);

#endif /* __HAL_UART_H__ */
