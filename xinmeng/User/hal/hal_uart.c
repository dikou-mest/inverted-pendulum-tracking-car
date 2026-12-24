/**
 * @file    hal_uart.c
 * @brief   蓝牙串口 USART2 环形缓冲中断接收、ASCII 调参协议解析与遥测上报实现
 * @note    支持的所有上位机指令（换行 \r\n 结尾）：
 *          - START / STOP         : 远程起停
 *          - ZERO / SAVE          : 标定当前角度为零点 / 保存全部参数到 Flash
 *          - TEL=1 / TEL=0        : 开启或关闭 20Hz 实时曲线遥测流
 *          - MODE=0 / MODE=1      : 切换循迹模式 / 纯平衡模式
 *          - P1= / I1= / D1= / POS= / PK= / P2= / I2= / P3= / D3= / SPD= : 在线改参
 */
#include "hal_uart.h"
#include "app_config.h"
#include "app_system.h"
#include "hal_camera.h"
#include "hal_flash.h"
#include "usart.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define UART_RX_RING_SIZE   128U
#define UART_CMD_LINE_SIZE  64U

static uint8_t s_ble_rx_byte = 0U;                  /* 单字节中断接收暂存变量 (USART2) */
static volatile uint8_t s_rx_ring[UART_RX_RING_SIZE]; /* USART2 中断接收环形队列 */
static volatile uint16_t s_rx_head = 0U;            /* 环形队列写指针（中断内递增） */
static volatile uint16_t s_rx_tail = 0U;            /* 环形队列读指针（主循环递增） */
static char s_cmd_buf[UART_CMD_LINE_SIZE];          /* 当前正在拼接的 ASCII 指令行 */
static uint8_t s_cmd_len = 0U;                      /* 指令行当前已收字符数 */
static uint8_t s_ble_tel_en = BLE_TELEMETRY_EN;     /* 1=允许按 50ms 周期自动上报遥测包 */

/**
 * @brief 清空接收缓冲并启动首次 USART2 中断接收
 */
void hal_uart_init(void)
{
    s_rx_head = 0U;
    s_rx_tail = 0U;
    s_cmd_len = 0U;
    HAL_UART_Receive_IT(&huart2, &s_ble_rx_byte, 1U);
}

/**
 * @brief HAL 串口接收完成回调：将字节压入环形缓冲区并重装下一次单字节中断接收
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        uint16_t next = (uint16_t)((s_rx_head + 1U) % UART_RX_RING_SIZE); /* 下一个写下标 */
        if (next != s_rx_tail)
        {
            s_rx_ring[s_rx_head] = s_ble_rx_byte;
            s_rx_head = next;
        }
        HAL_UART_Receive_IT(&huart2, &s_ble_rx_byte, 1U);
    }
    else if (huart->Instance == USART1)
    {
        /* 视觉数字识别模块帧解析 (AA d1 d2 d3 55)，使用 hal_camera 统一缓冲 */
        hal_camera_rx_cplt_isr();
    }
}

/**
 * @brief HAL 串口异常回调：遇到溢出错误 (ORE) 时清除标志并自动恢复接收，防止蓝牙/视觉断流卡死
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        __HAL_UART_CLEAR_OREFLAG(huart);
        HAL_UART_Receive_IT(&huart2, &s_ble_rx_byte, 1U);
    }
    else if (huart->Instance == USART1)
    {
        hal_camera_error_isr();
    }
}

/**
 * @brief 发送 ASCII 字符串到蓝牙模块
 */
void hal_uart_send_string(const char *str)
{
    if (str == NULL)
    {
        return;
    }
    HAL_UART_Transmit(&huart2, (const uint8_t *)str, (uint16_t)strlen(str), 20U);
}

/**
 * @brief MicroLIB printf 重定向至蓝牙调试串口 USART2
 */
int fputc(int ch, FILE *f)
{
    (void)f;
    uint8_t c = (uint8_t)ch; /* 待发送的单字节字符 */
    HAL_UART_Transmit(&huart2, &c, 1U, 5U);
    return ch;
}

/**
 * @brief 解析并执行单条以换行符分隔的串口调参指令
 */
static void uart_exec_line(const char *cmd,
                           ctrl_params_t *params,
                           const attitude_state_t *att,
                           system_status_t *sys)
{
    char resp[64]; /* 串口指令应答格式化缓冲 */

    if (strcmp(cmd, "START") == 0)
    {
        hal_uart_send_string(system_request_start() ? "OK:START\r\n" : "ERR:START\r\n");
    }
    else if (strcmp(cmd, "STOP") == 0)
    {
        system_request_stop();
        hal_uart_send_string("OK:STOP\r\n");
    }
    else if (strcmp(cmd, "ZERO") == 0)
    {
        /* 在当前 zero_angle_deg 上累加当前残留倾角，使当前姿态瞬间归零 */
        params->zero_angle_deg += att->pendulum_angle_deg;
        snprintf(resp, sizeof(resp), "OK:ZERO=%.2f\r\n", params->zero_angle_deg);
        hal_uart_send_string(resp);
    }
    else if (strcmp(cmd, "SAVE") == 0)
    {
        uint8_t ok = hal_flash_save_params(params); /* 写入 Flash 返回成功标志 */
        sys->flash_saved_flag = ok;
        hal_uart_send_string(ok ? "OK:SAVED\r\n" : "ERR:FLASH\r\n");
    }
    else if (strncmp(cmd, "TEL=", 4) == 0)
    {
        s_ble_tel_en = (uint8_t)(atoi(cmd + 4) != 0);
        hal_uart_send_string(s_ble_tel_en ? "OK:TEL=1\r\n" : "OK:TEL=0\r\n");
    }
    else if (strncmp(cmd, "P1=", 3) == 0)
    {
        params->upright_kp = strtof(cmd + 3, NULL);
    }
    else if (strncmp(cmd, "I1=", 3) == 0)
    {
        params->upright_ki = strtof(cmd + 3, NULL);
    }
    else if (strncmp(cmd, "D1=", 3) == 0)
    {
        params->upright_kd = strtof(cmd + 3, NULL);
    }
    else if (strncmp(cmd, "POS=", 4) == 0)
    {
        params->arm_pos_kp = strtof(cmd + 4, NULL);
    }
    else if (strncmp(cmd, "PK=", 3) == 0)
    {
        float val = strtof(cmd + 3, NULL);
        if (val < 0.0f)
        {
            val = 0.0f;
        }
        else if (val > PENDULUM_POS_ZERO_K_MAX)
        {
            val = PENDULUM_POS_ZERO_K_MAX;
        }
        params->arm_pos_zero_k = val;
    }
    else if (strncmp(cmd, "P2=", 3) == 0)
    {
        params->velocity_kp = strtof(cmd + 3, NULL);
    }
    else if (strncmp(cmd, "I2=", 3) == 0)
    {
        params->velocity_ki = strtof(cmd + 3, NULL);
    }
    else if (strncmp(cmd, "P3=", 3) == 0)
    {
        params->turn_kp = strtof(cmd + 3, NULL);
    }
    else if (strncmp(cmd, "D3=", 3) == 0)
    {
        params->turn_kd = strtof(cmd + 3, NULL);
    }
    else if (strncmp(cmd, "SPD=", 4) == 0)
    {
        params->base_speed_mm_s = strtof(cmd + 4, NULL);
    }
    else if (strncmp(cmd, "MODE=", 5) == 0)
    {
        sys->run_mode = (atoi(cmd + 5) != 0) ? RUN_MODE_BALANCE : RUN_MODE_TRACK;
        hal_uart_send_string((sys->run_mode == RUN_MODE_BALANCE) ? "OK:MODE=BAL\r\n" : "OK:MODE=TRK\r\n");
    }
}

/**
 * @brief 非阻塞取出环形缓冲中的字符拼行执行，并定时发出键值对遥测包
 */
void hal_uart_poll_commands(ctrl_params_t *params,
                            const attitude_state_t *att,
                            const pendulum_ctrl_state_t *ctrl,
                            const track_state_t *trk,
                            system_status_t *sys)
{
    static uint32_t s_last_tel_ms = 0U; /* 上一次发出遥测包的时间戳 */

    while (s_rx_tail != s_rx_head)
    {
        uint8_t ch = s_rx_ring[s_rx_tail]; /* 从环形队列取出的单字节 */
        s_rx_tail = (uint16_t)((s_rx_tail + 1U) % UART_RX_RING_SIZE);

        if (ch == '\r' || ch == '\n')
        {
            if (s_cmd_len > 0U)
            {
                s_cmd_buf[s_cmd_len] = '\0';
                uart_exec_line(s_cmd_buf, params, att, sys);
                s_cmd_len = 0U;
            }
        }
        else if (s_cmd_len < (UART_CMD_LINE_SIZE - 1U))
        {
            s_cmd_buf[s_cmd_len++] = (char)ch;
        }
        else
        {
            /* 行过长保护：丢弃超长残片防止缓冲越界 */
            s_cmd_len = 0U;
        }
    }

    /* 遥测字段说明: t=运行时间ms, st=系统状态, A=倾角deg, G=角速度deg/s, T=目标转速, VP=TIM8转速, PP=摆杆PWM, Pos=臂位置, AI=外环积分, VI=内环积分, PB=位置耦合偏置deg */
    (void)trk;
    if (s_ble_tel_en && (sys->tick_ms - s_last_tel_ms) >= BLE_TELEMETRY_MS)
    {
        s_last_tel_ms = sys->tick_ms;
        char tel[144]; /* 串口遥测文本格式化缓冲 */
        snprintf(tel, sizeof(tel),
                 "t:%lu,st:%u,A:%.2f,G:%.1f,T:%.0f,VP:%.0f,PP:%ld,Pos:%ld,AI:%.0f,VI:%.0f,PB:%.2f\r\n",
                 (unsigned long)ctrl->run_time_ms,
                 (unsigned)sys->state,
                 att->pendulum_angle_deg,
                 att->pendulum_gyro_dps,
                 ctrl->pendulum_target_cps,
                 ctrl->pendulum_speed_cps,
                 (long)ctrl->motor_pwm_p,
                 (long)ctrl->pendulum_pos_cnt,
                 ctrl->angle_err_sum,
                 ctrl->vel_err_integral,
                 ctrl->pos_zero_bias_deg);
        hal_uart_send_string(tel);
    }
}
