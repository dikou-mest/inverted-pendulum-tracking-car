#include "hal_uart.h"
#include "app_config.h"
#include "app_system.h"
#include "hal_flash.h"
#include "usart.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define UART_RX_RING_SIZE   128U
#define UART_CMD_LINE_SIZE  64U

static uint8_t s_ble_rx_byte = 0U;
static volatile uint8_t s_rx_ring[UART_RX_RING_SIZE];
static volatile uint16_t s_rx_head = 0U;
static volatile uint16_t s_rx_tail = 0U;
static char s_cmd_buf[UART_CMD_LINE_SIZE];
static uint8_t s_cmd_len = 0U;
static uint8_t s_ble_tel_en = BLE_TELEMETRY_EN;

void hal_uart_init(void)
{
    s_rx_head = 0U;
    s_rx_tail = 0U;
    s_cmd_len = 0U;
    HAL_UART_Receive_IT(&huart2, &s_ble_rx_byte, 1U);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        uint16_t next = (uint16_t)((s_rx_head + 1U) % UART_RX_RING_SIZE);
        if (next != s_rx_tail)
        {
            s_rx_ring[s_rx_head] = s_ble_rx_byte;
            s_rx_head = next;
        }
        HAL_UART_Receive_IT(&huart2, &s_ble_rx_byte, 1U);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        __HAL_UART_CLEAR_OREFLAG(huart);
        HAL_UART_Receive_IT(&huart2, &s_ble_rx_byte, 1U);
    }
}

void hal_uart_send_string(const char *str)
{
    if (str == NULL)
    {
        return;
    }
    HAL_UART_Transmit(&huart2, (const uint8_t *)str, (uint16_t)strlen(str), 10U);
}

/* 支持 MicroLIB printf 重定向至蓝牙调试串口 USART2 */
int fputc(int ch, FILE *f)
{
    (void)f;
    uint8_t c = (uint8_t)ch;
    HAL_UART_Transmit(&huart2, &c, 1U, 5U);
    return ch;
}

static void uart_exec_line(const char *cmd,
                           ctrl_params_t *params,
                           const attitude_state_t *att,
                           system_status_t *sys)
{
    char resp[64];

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
        params->zero_angle_deg += att->pendulum_angle_deg;
        snprintf(resp, sizeof(resp), "OK:ZERO=%.2f\r\n", params->zero_angle_deg);
        hal_uart_send_string(resp);
    }
    else if (strcmp(cmd, "SAVE") == 0)
    {
        uint8_t ok = hal_flash_save_params(params);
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

void hal_uart_poll_commands(ctrl_params_t *params,
                            const attitude_state_t *att,
                            const pendulum_ctrl_state_t *ctrl,
                            const track_state_t *trk,
                            system_status_t *sys)
{
    static uint32_t s_last_tel_ms = 0U;

    while (s_rx_tail != s_rx_head)
    {
        uint8_t ch = s_rx_ring[s_rx_tail];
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
            s_cmd_len = 0U;
        }
    }

    if (s_ble_tel_en && (sys->tick_ms - s_last_tel_ms) >= BLE_TELEMETRY_MS)
    {
        s_last_tel_ms = sys->tick_ms;
        char tel[112];
        snprintf(tel, sizeof(tel),
                 "A:%.2f,T:%.0f,VP:%.0f,PP:%ld,Pos:%ld,V:%.0f,D:%.0f,E:%.2f\r\n",
                 att->pendulum_angle_deg, ctrl->pendulum_target_cps,
                 ctrl->pendulum_speed_cps, (long)ctrl->motor_pwm_p, (long)ctrl->pendulum_pos_cnt,
                 ctrl->forward_speed, ctrl->odom_distance_mm, trk->line_error);
        hal_uart_send_string(tel);
    }
}
