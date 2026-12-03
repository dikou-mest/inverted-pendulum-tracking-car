#ifndef __HAL_UART_H__
#define __HAL_UART_H__

#include "common_typedef.h"

void hal_uart_init(void);
void hal_uart_send_string(const char *str);

/* 在主循环中非阻塞轮询处理蓝牙串口调试命令 */
void hal_uart_poll_commands(ctrl_params_t *params,
                            const attitude_state_t *att,
                            const pendulum_ctrl_state_t *ctrl,
                            const track_state_t *trk,
                            system_status_t *sys);

#endif /* __HAL_UART_H__ */
