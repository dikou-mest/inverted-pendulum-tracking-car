#ifndef __HAL_OLED_H__
#define __HAL_OLED_H__

#include "common_typedef.h"

void hal_oled_init(void);
void hal_oled_clear(void);
void hal_oled_show_line(uint8_t page, const char *str);

/* 三页交互菜单渲染函数 */
void hal_display_home(const system_status_t *sys,
                      const attitude_state_t *att,
                      const pendulum_ctrl_state_t *ctrl,
                      const track_state_t *trk,
                      const ctrl_params_t *params);

void hal_display_params(const system_status_t *sys, const ctrl_params_t *params);

void hal_display_sensor(const attitude_state_t *att,
                        const pendulum_ctrl_state_t *ctrl,
                        const track_state_t *trk,
                        uint8_t mpu_addr);

#endif /* __HAL_OLED_H__ */
