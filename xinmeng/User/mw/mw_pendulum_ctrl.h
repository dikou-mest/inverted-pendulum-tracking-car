#ifndef __MW_PENDULUM_CTRL_H__
#define __MW_PENDULUM_CTRL_H__

#include "common_typedef.h"

void mw_pendulum_ctrl_init(pendulum_ctrl_state_t *ctrl);
void mw_pendulum_ctrl_reset(pendulum_ctrl_state_t *ctrl);

/* 5ms 固定周期控制更新（测速、里程计、直立/速度/循迹闭环、落杆与一圈停车保护） */
void mw_pendulum_ctrl_step_5ms(system_status_t *sys,
                               const ctrl_params_t *params,
                               const attitude_state_t *att,
                               const track_state_t *trk,
                               pendulum_ctrl_state_t *ctrl);

#endif /* __MW_PENDULUM_CTRL_H__ */
