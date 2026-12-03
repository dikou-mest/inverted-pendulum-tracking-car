#ifndef __APP_SYSTEM_H__
#define __APP_SYSTEM_H__

#include "common_typedef.h"
#include "main.h"

extern system_status_t g_sys_status;
extern ctrl_params_t g_ctrl_params;
extern attitude_state_t g_attitude;
extern track_state_t g_track;
extern pendulum_ctrl_state_t g_ctrl_state;

void system_init(void);
void system_update(void);
uint8_t system_request_start(void);
void system_request_stop(void);

#endif /* __APP_SYSTEM_H__ */
