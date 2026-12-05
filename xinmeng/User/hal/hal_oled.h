/**
 * @file    hal_oled.h
 * @brief   0.96 寸 SSD1306 OLED (128×64, 软件 I2C PB11/PB13) 驱动与三页菜单渲染接口
 */
#ifndef __HAL_OLED_H__
#define __HAL_OLED_H__

#include "common_typedef.h"

/**
 * @brief 拉高软件 I2C 空闲电平、下发 SSD1306 初始化序列并清屏 (PB11/PB13 引脚由 MX_GPIO_Init 初始化)
 */
void hal_oled_init(void);

/**
 * @brief 全屏清零显存 (8 页 × 128 列)
 */
void hal_oled_clear(void);

/**
 * @brief 在指定字符页 (0~7，每行最多 21 个 6×8 ASCII 字符) 覆盖显示一行文本
 */
void hal_oled_show_line(uint8_t page, const char *str);

/**
 * @brief 渲染第 1 页 (HOME): 状态、倾角、ADC 原值/电压、速度里程、循迹状态与按键提示
 */
void hal_display_home(const system_status_t *sys,
                      const attitude_state_t *att,
                      const pendulum_ctrl_state_t *ctrl,
                      const track_state_t *trk,
                      const ctrl_params_t *params);

/**
 * @brief 渲染第 2 页 (PARAMS): 12 项控制参数及光标指示
 */
void hal_display_params(const system_status_t *sys, const ctrl_params_t *params);

/**
 * @brief 渲染第 3 页 (SENSOR): WDD35D4 详情、轮速、串级转速/PWM 及 8 路循迹明细
 */
void hal_display_sensor(const attitude_state_t *att,
                        const pendulum_ctrl_state_t *ctrl,
                        const track_state_t *trk);

#endif /* __HAL_OLED_H__ */
